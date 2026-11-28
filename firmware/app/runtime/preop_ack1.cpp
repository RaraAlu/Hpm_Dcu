#include "encos_driver.hpp"
#include "cycle_config.h"
#include "irq_cycle_profile.h"
#include "hpm_l1c_drv.h"
#include <cstring>
extern "C" char __app_load_addr__[], __etext[];

using namespace dcu::motor;

extern "C" {
static volatile struct {
    uint32_t complete, ic_enabled;
    struct { uint32_t id, begin, end, retired, valid, position, velocity, current; } rows[16];
} ack1_replay __attribute__((section(".noncacheable.bss")));
}

extern "C" DCU_FAST_CODE void dcu_profile_ack1_replay(void)
{
    // CAN1 RX ring from archived MIT command 1793. Local drivers have no transport binding.
    constexpr uint8_t payload[2][8] = {{0x20,0x80,0xb3,0x80,0x07,0xff,0x5e,0x5e},
                                        {0x20,0x7d,0x49,0x80,0x17,0xff,0x5e,0x5f}};
    static EncosMotorDriver drivers[2];
    CanFrame frames[2]{};
    for (unsigned i = 0; i < 2; ++i) {
        Routing route{};
        route.can_id = i + 1;
        route.current_limit_dA = 1;
        const auto *model = encos_config::find_model(i ? "7216" : "7220");
        if (!model || !drivers[i].configure_impedance(route, *model)) return;
        frames[i].id = route.can_id;
        frames[i].dlc = 8;
        frames[i].flags = 24;
        std::memcpy(frames[i].data, payload[i], 8);
    }
    ack1_replay.ic_enabled = l1c_ic_is_enabled();
    if (!ack1_replay.ic_enabled) return;
    constexpr uint32_t mask = HPM_L1C_CACHELINE_SIZE - 1U;
    const uint32_t base = reinterpret_cast<uint32_t>(__app_load_addr__) & ~mask;
    const uint32_t end = (reinterpret_cast<uint32_t>(__etext) + mask) & ~mask;
    for (unsigned pair = 0; pair < 8; ++pair) {
        // Invalidate XIP instruction lines equally before each pair, never between its two samples.
        l1c_ic_invalidate(base, end - base);
        l1c_fence_i();
        for (unsigned order = 0; order < 2; ++order) {
            const unsigned i = order ^ ((pair ^ (pair >> 1)) & 1U);
            Feedback feedback{};
            ack1_recording = 1;
            const auto begin = dcu_profile_stamp();
            const auto result = drivers[i].decode(frames[i], feedback);
            const auto finish = dcu_profile_stamp();
            ack1_recording = 0;
            auto &row = ack1_replay.rows[2 * pair + order];
            row.id = i + 1;
            row.begin = begin.cycles;
            row.end = finish.cycles;
            row.retired = finish.instructions - begin.instructions;
            row.valid = result == Result::Ok ? feedback.valid_fields : 0;
            row.position = feedback.position_urad;
            row.velocity = feedback.velocity_urad_s;
            row.current = feedback.current_cA;
        }
    }
    ack1_replay.complete = 1;
}
