/* The Game Boy link cable over the frontend's link bus: see link_sio.h.
 *
 * Wire protocol "gb-sio" (RetroArch libretro-common/link/PROTOCOLS.md): a
 * tick is half a CPU cycle at normal speed, 8388608 Hz, which is SameBoy's
 * own cycle unit (GB_run returns 8 MHz units). Every message is 8 bytes,
 * broadcast, stamped at the sender's promise:
 *   STATE (1): byte 2 = SB if ARMED else 0xFF, byte 3 bit 0 = ARMED
 *              (SC bit 7 set and no transfer running), byte 3 bit 4 = OFF
 *              (SC bit 7 clear). Sent on change.
 *   CLOCK (2): byte 2 = the byte the clocking end shifts out, byte 3 bit 1 =
 *              FAST (the Game Boy Color's 262144 Hz rate).
 * The end on the internal clock sends CLOCK as its transfer starts and shifts
 * in the byte of the peer's last STATE. A peer that is there but not armed
 * gives 0x00 when its serial port is OFF (a Game Boy not shifting holds its
 * line low, SameBoy's own model) and 0xFF otherwise (it clocks a transfer of
 * its own); only a missing peer is an open line, 0xFF. A driver that never
 * sends OFF reads as 0xFF, as before.
 *
 * ONE VERDICT PER TRANSFER. Whether a transfer took place is decided once, by
 * the clocking end, out of the last STATE it heard, and rides in CLOCK's
 * spare bytes; the peer follows it at the clock's stamp instead of asking
 * whether it is armed itself (asked separately, the two ends answer from
 * moments a horizon apart and can disagree, which leaves one Game Boy a byte
 * ahead for good). The layout Gambatte Link and mGBA Link use too:
 *   byte 3 bit 2  VERDICT, the clock carries one
 *   byte 3 bit 3  TOOK, the clocker counted the peer as armed
 *   byte 4        the byte taken from the peer (0x00/0xFF if none, above)
 *   bytes 5-7     transfers that took place, little-endian, 24 bits
 * A CLOCK without a verdict (a driver that sends none) is taken if the peer
 * is ARMED within the transfer's length (8192 ticks, 256 when FAST) of its
 * stamp, else dropped. A count out of step is logged as "Link cable: desync
 * at transfer N".
 *
 * Determinism: messages are acted on at their landing tick, between
 * instructions, never when they arrive; nothing reads a host clock. */

#include <string.h>
#include "link_sio.h"       /* libretro.h first: libretro_link.h needs it */
#include "libretro_link.h"

#define LINK_SIO_PORT     0
#define LINK_SIO_PROTOCOL "gb-sio"
#define LINK_SIO_RATE     8388608ULL
/* One Game Boy frame: 70224 CPU cycles at 4 MHz = 140448 ticks. */
#define LINK_SIO_SPAN     140448ULL

#define LINK_XFER_NORMAL  8192ULL
#define LINK_XFER_FAST    256ULL

/* How far ahead a console promises to send nothing, which is how late each
 * message lands and how far the consoles run between two meetings. The
 * clocking end finds the other re-armed only if the game leaves about two
 * horizons and an interrupt between two bytes (Pokémon leaves about 2600
 * ticks). Every horizon the consoles wait for each other, and here they are
 * two OS threads, where a meeting costs far more than a cothread switch: so
 * a cable in use promises 512 (64 after a FAST transfer), an idle one 2048. */
#define LINK_HORIZON_IN_USE 512ULL
#define LINK_HORIZON_FAST   64ULL
#define LINK_HORIZON_IDLE   2048ULL
/* The cable counts as in use for an eighth of a second after a clock. */
#define LINK_IN_USE_HOLD    1048576ULL

#define LINK_MSG_SIZE    8
#define LINK_MSG_STATE   1
#define LINK_MSG_CLOCK   2
#define LINK_FLAG_ARMED  1
#define LINK_FLAG_FAST   2
#define LINK_FLAG_VERDICT 4
#define LINK_FLAG_TOOK   8
#define LINK_FLAG_OFF    16
#define LINK_NUMBER_MASK 0xFFFFFFu
/* Messages landed and not yet applied. A Game Boy Color's fast serial port
   (8 KB/s each way, both peers armed and taking turns) queues many within one
   horizon: as many as gambatte-link's queue holds. */
#define LINK_PENDING_MAX 128

#define GB_IO_SB_INDEX 0x01
#define GB_IO_SC_INDEX 0x02

struct link_pending
{
    uint64_t tick;
    uint8_t type, sb, flags;
    uint32_t number;
};

/* Multitap's RETRO_ENVIRONMENT_EXT_LINK_WANTED (libretro_extensions.h in
   Multitap's host-libretro; PRIVATE, so other frontends answer false): the
   game clocked a byte on the cable and no peer is on it. The frontend may
   offer to plug more consoles in. */
#define RETRO_ENVIRONMENT_EXT_LINK_WANTED (RETRO_ENVIRONMENT_PRIVATE | 0x4D08)

static struct
{
    struct retro_link_interface iface;
    bool have_iface;
    retro_log_printf_t log;
    retro_environment_t environ_cb;   /* for EXT_LINK_WANTED */
    retro_link_port_t *handle;
    GB_gameboy_t *gb;
    uint8_t *io;                 /* the Game Boy's IO registers (SB, SC) */

    uint64_t frame_start;        /* the frame edge this retro_run started at */
    uint64_t now;                /* where the console stands, in ticks */
    uint64_t promise, grant, last_stamp;
    bool on_bus;                 /* a peer at the other end of the cable */
    int index;

    /* The peer's serial register, from its last STATE that has landed. */
    uint8_t peer_sb;
    bool peer_armed;
    bool peer_off;               /* its serial port is off: it gives 0 bits */
    /* What this console last said, so a game polling SC doesn't flood the wire. */
    uint8_t last_sb, last_flags;
    bool published;

    uint64_t last_clock;
    bool clock_seen, fast_seen;

    /* This console clocks a transfer: the peer's byte, shifted in bit by bit. */
    bool master_active;
    uint8_t master_in;
    unsigned master_bits;

    /* A peer's CLOCK, waiting for this console to be armed. */
    bool clock_ready, clock_fast;
    uint64_t clock_at;
    uint8_t clock_sb;
    /* Whether that clock came with a verdict: then clock_ready is set only
       if the clocker took this console's byte, and the transfer starts at
       the stamp whatever this console thinks of it then. */
    bool clock_verdict;
    /* Transfers that took place on this cable, as the last verdict sent or
       followed counted them, and whether there was one since the cable
       last changed. */
    uint32_t transfer_number;
    bool number_synced;
    /* ... and taken: its bits shifted in over the transfer's length. */
    bool slave_active;
    unsigned slave_bits;
    uint64_t slave_next_bit, slave_bit_ticks;

    struct link_pending pending[LINK_PENDING_MAX];
    unsigned pending_count;
} link;

static const struct retro_link_port_info link_port_info = {
    LINK_SIO_PORT, LINK_SIO_PROTOCOL, "Link cable", LINK_SIO_RATE, 2, 0, 0
};
static const struct retro_link_port_info *const link_port_list[] = {&link_port_info, NULL};

static uint64_t max_u64(uint64_t a, uint64_t b)
{
    return a > b ? a : b;
}

static uint64_t min_u64(uint64_t a, uint64_t b)
{
    return a < b ? a : b;
}

static bool in_use(void)
{
    return link.clock_seen && link.now - link.last_clock < LINK_IN_USE_HOLD;
}

static uint64_t horizon(void)
{
    if (link.fast_seen) {
        return LINK_HORIZON_FAST;
    }
    return in_use() ? LINK_HORIZON_IN_USE : LINK_HORIZON_IDLE;
}

static void forget_peer(void)
{
    link.peer_sb = 0xFF;
    link.peer_armed = false;
    link.peer_off = false;
    link.published = false;
    link.clock_ready = false;
    link.clock_verdict = false;
    link.pending_count = 0;
    /* A new cable: its transfers are counted afresh. */
    link.transfer_number = 0;
    link.number_synced = false;
}

static void read_membership(void)
{
    unsigned count = 0;
    link.index = link.iface.peers(link.handle, &count);
    link.on_bus = link.index >= 0 && count == 2;
    forget_peer();
}

static void wire(uint8_t type, uint8_t sb, uint8_t flags, uint8_t taken, uint32_t number)
{
    uint8_t msg[LINK_MSG_SIZE] = {0};
    uint64_t stamp = max_u64(max_u64(link.now + horizon(), link.promise), link.last_stamp);
    msg[0] = type;
    msg[1] = (uint8_t)(link.index >= 0 ? link.index : 0);
    msg[2] = sb;
    msg[3] = flags;
    msg[4] = taken;
    msg[5] = (uint8_t)(number & 0xFF);
    msg[6] = (uint8_t)((number >> 8) & 0xFF);
    msg[7] = (uint8_t)((number >> 16) & 0xFF);
    link.last_stamp = stamp;
    link.iface.send_msg(link.handle, stamp, RETRO_LINK_BROADCAST, msg, sizeof(msg));
}

static bool busy(void)
{
    return link.master_active || link.slave_active;
}

/* A STATE when what a peer would read changed. */
static void publish_state(void)
{
    uint8_t sc, flags = 0, out;
    if (!link.on_bus) {
        link.published = false;
        return;
    }
    sc = link.io[GB_IO_SC_INDEX];
    if ((sc & 0x80) && !(sc & 0x01) && !busy()) {
        flags |= LINK_FLAG_ARMED;
    }
    if (!(sc & 0x80)) {
        flags |= LINK_FLAG_OFF;
    }
    out = (flags & LINK_FLAG_ARMED) ? link.io[GB_IO_SB_INDEX] : 0xFF;
    if (link.published && out == link.last_sb && flags == link.last_flags) {
        return;
    }
    link.last_sb = out;
    link.last_flags = flags;
    link.published = true;
    wire(LINK_MSG_STATE, out, flags, 0, 0);
}

static void received(uint64_t tick, const uint8_t *data, size_t len)
{
    struct link_pending *msg;
    if (len != LINK_MSG_SIZE) {
        return;
    }
    if (link.pending_count >= LINK_PENDING_MAX) {
        /* Dropped rather than applied early, which would depend on when it
           arrived. */
        link.log(RETRO_LOG_WARN, "Link cable: message queue full, one dropped\n");
        return;
    }
    msg = &link.pending[link.pending_count++];
    msg->tick = tick;
    msg->type = data[0];
    msg->sb = data[2];
    msg->flags = data[3];
    msg->number = (uint32_t)data[5] | ((uint32_t)data[6] << 8) | ((uint32_t)data[7] << 16);
}

static void drain(void)
{
    uint8_t buf[LINK_MSG_SIZE];
    for (;;) {
        uint64_t tick = 0;
        size_t len = sizeof(buf);
        if (link.iface.recv_msg(link.handle, &tick, NULL, buf, &len)) {
            received(tick, buf, len);
            continue;
        }
        if (len == 0) {
            return;
        }
        /* Longer than any message of ours: discarded. */
        link.iface.recv_msg(link.handle, NULL, NULL, NULL, NULL);
    }
}

static void advance(uint64_t local, uint64_t frame_end, bool frame_end_publish)
{
    uint32_t wake = RETRO_LINK_WAKE_NONE;
    uint64_t request;
    link.promise = max_u64(link.promise, frame_end_publish ? local : local + horizon());
    request = frame_end_publish ? local : min_u64(local + horizon(), frame_end);
    link.grant = link.iface.advance(link.handle, local, link.promise, request, &wake);
    if (wake & RETRO_LINK_WAKE_TOPOLOGY) {
        read_membership();
    }
    drain();
}

static void desync(uint32_t number)
{
    link.log(RETRO_LOG_WARN, "Link cable: desync at transfer %u\n", (unsigned)number);
}

/* The clocker's verdict on a transfer: the count is checked against this
   console's, and the transfer is shifted in at the stamp exactly when the
   clocker took this console's byte, never otherwise. */
static void follow_verdict(const struct link_pending *msg)
{
    bool took = (msg->flags & LINK_FLAG_TOOK) != 0;
    uint32_t expected = took ? ((link.transfer_number + 1) & LINK_NUMBER_MASK) : link.transfer_number;
    if (link.number_synced && msg->number != expected) {
        desync(msg->number);
    }
    link.transfer_number = msg->number;
    link.number_synced = true;
    link.clock_ready = took;
    link.clock_verdict = true;
}

static void transfer_done(void)
{
    link.published = false;
}

/* What lands or comes due by now, between two instructions. */
static void due(void)
{
    uint8_t sc;
    while (link.pending_count > 0 && link.pending[0].tick <= link.now) {
        struct link_pending msg = link.pending[0];
        memmove(&link.pending[0], &link.pending[1], sizeof(link.pending[0]) * (link.pending_count - 1));
        link.pending_count--;
        if (msg.type == LINK_MSG_STATE) {
            link.peer_sb = msg.sb;
            link.peer_armed = (msg.flags & LINK_FLAG_ARMED) != 0;
            link.peer_off = (msg.flags & LINK_FLAG_OFF) != 0;
        }
        else if (msg.type == LINK_MSG_CLOCK) {
            link.last_clock = msg.tick;
            link.clock_seen = true;
            if (msg.flags & LINK_FLAG_VERDICT) {
                follow_verdict(&msg);
            }
            else {
                link.clock_ready = true;
                link.clock_verdict = false;
            }
            link.clock_at = msg.tick;
            link.clock_sb = msg.sb;
            link.clock_fast = (msg.flags & LINK_FLAG_FAST) != 0;
        }
    }

    /* A peer's clock. With a verdict that took this console's byte: taken at
       its stamp; not armed on the external clock then, the two ends
       disagree, and it is dropped rather than shifted into whatever the game
       arms next. Without a verdict: taken if this console is armed within
       the transfer's length, else dropped. */
    if (link.clock_ready && link.clock_verdict && link.now >= link.clock_at &&
        ((link.io[GB_IO_SC_INDEX] & 0x81) != 0x80 || busy())) {
        link.clock_ready = false;
        desync(link.transfer_number);
    }
    if (link.clock_ready && link.now >= link.clock_at && !busy()) {
        uint64_t length = link.clock_fast ? LINK_XFER_FAST : LINK_XFER_NORMAL;
        sc = link.io[GB_IO_SC_INDEX];
        if ((sc & 0x81) == 0x80) {
            link.clock_ready = false;
            link.slave_active = true;
            link.slave_bits = 0;
            link.slave_bit_ticks = length / 8;
            link.slave_next_bit = link.now + link.slave_bit_ticks;
            link.fast_seen = link.clock_fast;
            publish_state();
        }
        else if (link.now > link.clock_at + length) {
            link.clock_ready = false;
        }
    }

    /* The clocked transfer's bits, at their times. */
    while (link.slave_active && link.now >= link.slave_next_bit) {
        GB_serial_set_data_bit(link.gb, (link.clock_sb >> (7 - link.slave_bits)) & 1);
        link.slave_bits++;
        link.slave_next_bit += link.slave_bit_ticks;
        if (link.slave_bits == 8) {
            link.slave_active = false;
            transfer_done();
        }
    }
}

/* SameBoy, this console on the internal clock: the first bit of a transfer
   starts it (SC written with 0x81), the others are its next bits. */
static void serial_bit_start(GB_gameboy_t *gb, bool bit_to_send)
{
    uint8_t sc, flags;
    bool took;
    (void)gb;
    (void)bit_to_send;
    if (link.master_active) {
        return;
    }
    link.master_active = true;
    link.master_bits = 0;
    link.master_in = 0xFF;
    if (!link.on_bus) {
        /* The game clocks a byte and nobody is on the cable: the frontend
           may offer more consoles (EXT_LINK_WANTED). */
        if (link.handle && link.environ_cb) {
            link.environ_cb(RETRO_ENVIRONMENT_EXT_LINK_WANTED, (void *)"gb-sio");
        }
        return;
    }
    due();
    sc = link.io[GB_IO_SC_INDEX];
    link.fast_seen = GB_is_cgb(link.gb) && (sc & 0x02);
    link.last_clock = link.now;
    link.clock_seen = true;
    /* The verdict, decided here once and sent with the clock: whether the
       peer counts as armed, and the byte taken from it. Not armed, the
       peer still drives the line: 0x00 with its port off, 0xFF while it
       clocks a transfer of its own. The peer follows it rather than deciding for itself a horizon
       later. A byte taken is consumed: the peer says it is armed again once
       it re-arms. */
    took = link.peer_armed;
    link.master_in = took ? link.peer_sb : (link.peer_off ? 0x00 : 0xFF);
    flags = LINK_FLAG_VERDICT | (took ? LINK_FLAG_TOOK : 0) | (link.fast_seen ? LINK_FLAG_FAST : 0);
    if (took) {
        link.transfer_number = (link.transfer_number + 1) & LINK_NUMBER_MASK;
        link.peer_armed = false;
    }
    link.number_synced = true;
    wire(LINK_MSG_CLOCK, link.io[GB_IO_SB_INDEX], flags, link.master_in, link.transfer_number);
    publish_state();
}

static bool serial_bit_end(GB_gameboy_t *gb)
{
    bool bit;
    (void)gb;
    if (!link.master_active) {
        return true;
    }
    bit = (link.master_in >> (7 - link.master_bits)) & 1;
    link.master_bits++;
    if (link.master_bits == 8) {
        link.master_active = false;
        transfer_done();
    }
    return bit;
}

bool link_sio_init(retro_environment_t environ_cb, retro_log_printf_t log)
{
    memset(&link, 0, sizeof(link));
    link.log = log;
    link.environ_cb = environ_cb;
    link.iface.interface_version = RETRO_LINK_INTERFACE_VERSION;
    link.iface.ports = link_port_list;
    link.have_iface = environ_cb(RETRO_ENVIRONMENT_GET_LINK_INTERFACE, &link.iface);
    if (link.have_iface) {
        link.log(RETRO_LOG_INFO, "Link cable: the frontend hosts a link bus\n");
    }
    return link.have_iface;
}

bool link_sio_attach(GB_gameboy_t *gb)
{
    size_t size = 0;
    if (!link.have_iface || GB_is_sgb(gb)) {
        return false;
    }
    link.handle = link.iface.attach(LINK_SIO_PORT, LINK_SIO_PROTOCOL, LINK_SIO_RATE);
    if (!link.handle) {
        return false;
    }
    link.gb = gb;
    link.io = GB_get_direct_access(gb, GB_DIRECT_ACCESS_IO, &size, NULL);
    link.frame_start = link.now = 0;
    link.promise = link.last_stamp = 0;
    link.grant = RETRO_LINK_UNBOUNDED;
    link.master_active = link.slave_active = false;
    link.clock_seen = link.fast_seen = false;
    read_membership();
    GB_set_serial_transfer_bit_start_callback(gb, serial_bit_start);
    GB_set_serial_transfer_bit_end_callback(gb, serial_bit_end);
    link.log(RETRO_LOG_INFO, "Link cable: port attached (%s)\n", link.on_bus ? "a peer is plugged in" : "nothing plugged in yet");
    return true;
}

void link_sio_detach(void)
{
    if (!link.handle) {
        return;
    }
    GB_set_serial_transfer_bit_start_callback(link.gb, NULL);
    GB_set_serial_transfer_bit_end_callback(link.gb, NULL);
    link.iface.detach(link.handle);
    link.handle = NULL;
    link.gb = NULL;
    link.io = NULL;
}

bool link_sio_attached(void)
{
    return link.handle != NULL;
}

void link_sio_reset(void)
{
    /* The reset button: this console's side of the wire starts over; the
       cable, the ticks and what the peer said stay. */
    link.master_active = link.slave_active = false;
    link.published = false;
}

void link_sio_run_frame(void)
{
    uint64_t frame_end = link.frame_start + LINK_SIO_SPAN;

    /* The frame-start advance, at the edge: the carry past the last frame
       end (link.now) is run in this frame. */
    advance(link.frame_start, frame_end, false);
    while (link.now < frame_end) {
        if (link.grant != RETRO_LINK_UNBOUNDED && link.now >= link.grant) {
            /* Past the grant (an instruction may finish beyond it): counts
               as stopped at the grant. */
            advance(link.grant, frame_end, false);
            continue;
        }
        due();
        link.now += GB_run(link.gb);
        publish_state();
    }
    /* The frame-end publish: asks for nothing. */
    advance(frame_end, frame_end, true);
    link.frame_start = frame_end;
}
