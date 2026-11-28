// Offline only. Compile with the same RK headers; never open an EtherCAT device.
#include "warmup_gate.cc"
#include <cassert>

extern "C" void __real_ecrt_domain_process(ec_domain_t *) {}
extern "C" size_t __real_ecrt_master_send(ec_master_t *) { return 0; }
int queue_error;
unsigned queued;
extern "C" void __real_ecrt_domain_queue(ec_domain_t *)
{
    ++queued;
    if (queue_error) errno = queue_error;
}

int main(int argc, char **)
{
    int pair[2];
    assert(socketpair(AF_UNIX, SOCK_SEQPACKET, 0, pair) == 0);
    control_fd = pair[1];
    std::array<uint8_t, sizeof(pdo::Output) + sizeof(pdo::Input)> data{};
    output = 0;
    input = sizeof(pdo::Output);
    image = data.data();
    errno = 0;
    __wrap_ecrt_domain_queue(domain);
    assert(errno == 0 && queued == 1); // Empty control socket sets EAGAIN only inside the observer.
    queue_error = EIO;
    __wrap_ecrt_domain_queue(domain);
    assert(errno == EIO && queued == 2); // The real IgH error must still reach the caller.
    queue_error = 0;
    errno = 0;
    __wrap_ecrt_master_send(nullptr);

    assert(send(pair[0], "A", 1, 0) == 1);
    for (unsigned n = 1; n <= 13; ++n) {
        const bool mit = n == 13;
        pdo::Output out{};
        pdo::BoardCommand cmd{};
        cmd.CycleSeq = n;
        cmd.BoardControl = 1;
        if (mit) {
            cmd.AxisEnableMask = dcu_profile_pdo::axis_mask;
            for (const auto &bus : pdo::motor_buses) cmd.ChannelEnableMask |= 1U << bus.number;
        }
        pdo::begin(out, cmd);
        for (unsigned i = 0; i < pdo::motor_buses.size(); ++i) {
            pdo::ChannelCommand ch{};
            ch.ChannelControl = mit ? 1 : 2;
            for (const auto &m : pdo::motors)
                if (mit && m.bus == pdo::motor_buses[i].number) ch.ActiveMask |= m.channel_bit;
            pdo::motor_channel(out, i, ch);
        }
        if (mit) {
            pdo::MotorCommand m{};
            m.ControlWord = 9;
            m.Mode = 4;
            for (unsigned i = 0; i < pdo::motors.size(); ++i) pdo::command(out, i, m);
        }
        pdo::BoardFeedback fb{};
        // Before queue(n), process the returned LRW n-1. It carries SM3 for n-2.
        fb.AcceptedCycleSeq = (n == 6 && argc > 1) ? n - 3 : n - 2;
        fb.PublishSeq = 100 + n;
        std::memcpy(image + input, &fb, sizeof(fb));
        std::memcpy(image + output, out.data(), out.size());
        wc_seen = op_seen = operational = complete = true;
        wkc = 3;
        errno = 0;
        __wrap_ecrt_domain_process(domain);
        __wrap_ecrt_domain_queue(domain);
        __wrap_ecrt_master_send(nullptr);
        char token;
        if (n < 12) assert(recv(pair[0], &token, 1, MSG_DONTWAIT) == -1 && errno == EAGAIN);
        if (n == 12) assert(recv(pair[0], &token, 1, MSG_DONTWAIT) == 1 && token == 'R');
    }
    std::array<Row, 10> rows{};
    assert(recv(pair[0], rows.data(), sizeof(rows), MSG_DONTWAIT) == sizeof(rows));
    for (unsigned i = 0; i < rows.size(); ++i)
        assert(rows[i].command == 2 + i && rows[i].accepted == 2 + i && rows[i].wkc == 3 && rows[i].return_frame == 3 + i);
    assert(fired && queued == 15);
}
