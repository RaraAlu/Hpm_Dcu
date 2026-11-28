// Test-only observer for the production RK IgH calls. Never constructs or modifies a PDO.
#include <ecrt.h>
#include <dcu_device_pdo.hpp>
#include <array>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

extern "C" decltype(ecrt_slave_config_reg_pdo_entry_pos) __real_ecrt_slave_config_reg_pdo_entry_pos;
extern "C" decltype(ecrt_domain_data) __real_ecrt_domain_data;
extern "C" decltype(ecrt_domain_state) __real_ecrt_domain_state;
extern "C" decltype(ecrt_slave_config_state) __real_ecrt_slave_config_state;
extern "C" decltype(ecrt_domain_queue) __real_ecrt_domain_queue;
extern "C" decltype(ecrt_domain_process) __real_ecrt_domain_process;
extern "C" decltype(ecrt_master_send) __real_ecrt_master_send;

namespace {
namespace pdo = dcu_profile_pdo::device;
int control_fd = -1, output = -1, input = -1;
ec_domain_t *domain;
ec_slave_config_t *slave;
uint8_t *image;
bool wc_seen, op_seen, operational, complete, armed, fired, pending;
bool cancelled;
unsigned wkc, good;
uint32_t prev_seq, prev_pub;
struct Frame {
    uint32_t sequence, send_us;
    bool valid, checked_empty;
};
Frame queued_frame{}, last_sent{}, preceding{};
bool returned;
uint32_t receive_us;
size_t last_send_bytes;
pdo::BoardFeedback returned_sm3{};
#ifdef DCU_CAPTURE_SM3
uint32_t mit_sequence;
bool captured_n1;
#endif
struct Row { uint32_t command, accepted, publish, wkc, return_frame, command_send_us, next_send_us, receive_us; };
std::array<Row, 10> window{};

uint32_t host_us()
{
    timespec now{};
    clock_gettime(CLOCK_MONOTONIC, &now);
    return uint32_t(uint64_t(now.tv_sec) * 1000000 + now.tv_nsec / 1000);
}

[[noreturn]] void stop(const char *why)
{
    dprintf(STDERR_FILENO, "warmup_stop %s (good=%u previous=%u)\n", why, good, prev_seq);
    _exit(82); // No unverified output is queued. Process exit releases the master.
}

__attribute__((constructor)) void initialize()
{
    const char *fd = getenv("DCU_WARMUP_FD");
    if (!fd) stop("missing control socket");
    control_fd = atoi(fd);
}

template<class T> T read(const uint8_t *p)
{
    T v;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

void observe()
{
    const auto *out = image + output;
    const auto cmd = read<pdo::BoardCommand>(out);
    if (!armed) {
        char token;
        const auto n = recv(control_fd, &token, 1, MSG_DONTWAIT);
        if (n == 1 && token == 'A') armed = true;
        else if (n >= 0 || errno != EAGAIN) stop("invalid control socket");
    }
    if (cmd.AxisEnableMask && (!armed || fired || cancelled || good < window.size())) stop("unexpected motor request");
    if (!armed || fired || cancelled) return;
    if (!cmd.AxisEnableMask && (cmd.BoardControl & 2U)) {
        // Forward the driver's stop unchanged, but never authorize a shot after it.
        cancelled = true;
        send(control_fd, "F", 1, MSG_DONTWAIT | MSG_NOSIGNAL);
        return;
    }
    if (!wc_seen || !op_seen || !complete || wkc != 3 || !operational) {
        dprintf(STDERR_FILENO, "warmup_link cmd=%u wc_seen=%d complete=%d wkc=%u op_seen=%d op=%d\n",
                cmd.CycleSeq, wc_seen, complete, wkc, op_seen, operational);
        stop("incomplete WKC or not OP");
    }
    if (!returned || !last_sent.valid) {
        dprintf(STDERR_FILENO, "warmup_return processed=%d tagged_send=%d bytes=%zu wkc=%u queueing=%u\n",
                returned, last_sent.valid, last_send_bytes, wkc, cmd.CycleSeq);
        stop("missing completed LRW");
    }
    const auto fb = returned_sm3;
    if (cmd.BoardControl != 1 || (fb.BoardStatus & 0xfc) || pdo::device_faults(fb)) stop("not healthy RUN");
    if (pending) {
        if (last_sent.sequence != prev_seq || cmd.CycleSeq != last_sent.sequence + 1U ||
            fb.PublishSeq != prev_pub + 1U || !preceding.valid || last_sent.sequence != preceding.sequence + 1U ||
            fb.AcceptedCycleSeq != preceding.sequence) {
            dprintf(STDERR_FILENO, "warmup_seq expected=%u returned_lrw=%u accepted=%u queueing=%u publish_before=%u publish_after=%u wkc=%u\n",
                    preceding.sequence, last_sent.sequence, fb.AcceptedCycleSeq, cmd.CycleSeq, prev_pub, fb.PublishSeq, wkc);
            stop("SM2/SM3 sequence discontinuity");
        }
        if (preceding.checked_empty) {
            window[good % window.size()] = {preceding.sequence, fb.AcceptedCycleSeq, fb.PublishSeq, wkc,
                last_sent.sequence, preceding.send_us, last_sent.send_us, receive_us};
            if (++good == window.size() && send(control_fd, "R", 1, MSG_DONTWAIT | MSG_NOSIGNAL) != 1)
                stop("cannot signal readiness");
        }
    }
    const bool motor = cmd.AxisEnableMask != 0;
    if (motor && cmd.AxisEnableMask != dcu_profile_pdo::axis_mask) stop("partial motor inventory");
    for (const auto &bus : pdo::motor_buses) {
        unsigned mask = 0;
        for (const auto &m : pdo::motors) if (m.bus == bus.number) mask |= m.channel_bit;
        const auto ch = read<pdo::ChannelCommand>(out + bus.rx_offset);
        if (bool(cmd.ChannelEnableMask & (1U << bus.number)) != motor ||
            ch.ActiveMask != (motor ? mask : 0U) || ch.ChannelControl != (motor ? 1 : 2))
            stop("unexpected motor bus enable");
    }
    for (const auto &m : pdo::motors) {
        pdo::MotorCommand expected{};
#ifdef DCU_COMPACT_MOTOR_PDO
        if (motor && m.brand == "encos") expected = {0, 0, 0, 0x7f, 0xff, 0x7f, 0xf7, 0xff};
        if (motor && m.brand != "encos" && m.brand != "bjcx") stop("unsupported compact motor");
#else
        if (motor) { expected.ControlWord = 9; expected.Mode = 4; }
#endif
        if (std::memcmp(out + m.rx_offset, &expected, sizeof(expected))) stop("unexpected motor payload");
    }
    if (motor) {
        // A single bounded message, not ten file writes in the realtime thread.
        std::array<Row, 10> ordered;
        for (unsigned i = 0; i < ordered.size(); ++i) ordered[i] = window[(good + i) % window.size()];
        if (send(control_fd, ordered.data(), sizeof(ordered), MSG_DONTWAIT | MSG_NOSIGNAL) != sizeof(ordered))
            stop("cannot preserve pre-command evidence");
        fired = true;
#ifdef DCU_CAPTURE_SM3
        mit_sequence = cmd.CycleSeq;
#endif
    }
    prev_seq = cmd.CycleSeq;
    prev_pub = fb.PublishSeq;
    pending = true;
}
}

extern "C" int __wrap_ecrt_slave_config_reg_pdo_entry_pos(ec_slave_config_t *sc, uint8_t sm, unsigned p,
                                                   unsigned e, ec_domain_t *d, unsigned *bits)
{
    int result = __real_ecrt_slave_config_reg_pdo_entry_pos(sc, sm, p, e, d, bits);
    if ((domain && domain != d) || (slave && slave != sc)) stop("multiple domains or slaves");
    domain = d;
    slave = sc;
    if (!p && !e && sm == 2) output = result;
    if (!p && !e && sm == 3) input = result;
    return result;
}

extern "C" uint8_t *__wrap_ecrt_domain_data(ec_domain_t *d)
{
    image = __real_ecrt_domain_data(d);
    const size_t bytes = ecrt_domain_size(d);
    if (!image || d != domain || input < 0 || output < 0 ||
        input + sizeof(pdo::Input) > bytes || output + sizeof(pdo::Output) > bytes ||
        !(input + sizeof(pdo::Input) <= size_t(output) || output + sizeof(pdo::Output) <= size_t(input)))
        stop("invalid PDO binding");
    return image;
}

extern "C" void __wrap_ecrt_domain_state(const ec_domain_t *d, ec_domain_state_t *state)
{
    __real_ecrt_domain_state(d, state);
    wc_seen = d == domain;
    complete = state->wc_state == EC_WC_COMPLETE;
    wkc = state->working_counter;
}

extern "C" void __wrap_ecrt_slave_config_state(const ec_slave_config_t *sc, ec_slave_config_state_t *state)
{
    __real_ecrt_slave_config_state(sc, state);
    op_seen = sc == slave;
    operational = state->online && state->operational && state->al_state == 8;
}

extern "C" void __wrap_ecrt_domain_queue(ec_domain_t *d)
{
    if (!image || d != domain) stop("unexpected queue");
    // Legacy IgH reports ioctl errors through errno, even for void functions.
    // Do not let the diagnostic socket's EAGAIN impersonate an IgH failure.
    const int caller_errno = errno;
    observe();
    queued_frame = {read<pdo::BoardCommand>(image + output).CycleSeq, 0, true, armed && !fired && !cancelled};
    returned = false;
    wc_seen = op_seen = false;
    errno = caller_errno;
    __real_ecrt_domain_queue(d);
}

extern "C" size_t __wrap_ecrt_master_send(ec_master_t *master)
{
    const auto start = host_us();
    const auto bytes = __real_ecrt_master_send(master);
    last_send_bytes = bytes;
    // In callback mode the RK ioctl deliberately reports zero bytes on success.
    // This tags only the send attempt; OP, complete WKC and wire ACK must still match.
    if (queued_frame.valid && !errno) {
        preceding = last_sent;
        last_sent = queued_frame;
        last_sent.send_us = start;
    } else {
        last_sent = {};
    }
    queued_frame = {};
    return bytes;
}

extern "C" void __wrap_ecrt_domain_process(ec_domain_t *d)
{
    __real_ecrt_domain_process(d);
    if (d == domain && image && input >= 0 && !errno) {
        if (returned && armed && !fired) stop("duplicate LRW process");
        receive_us = host_us();
        returned_sm3 = read<pdo::BoardFeedback>(image + input);
        returned = true;
#ifdef DCU_CAPTURE_SM3
        if (fired && !captured_n1 && preceding.valid && preceding.sequence == mit_sequence &&
            last_sent.valid && last_sent.sequence == mit_sequence + 1U) {
            captured_n1 = true;
            struct { uint32_t lrw; pdo::Input bytes; } capture;
            static_assert(sizeof(capture) == 4 + sizeof(pdo::Input));
            capture.lrw = last_sent.sequence;
            std::memcpy(capture.bytes.data(), image + input, capture.bytes.size());
            (void)send(control_fd, &capture, sizeof(capture), MSG_DONTWAIT | MSG_NOSIGNAL);
        }
#endif
    }
}
