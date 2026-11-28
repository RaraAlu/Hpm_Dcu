"""Decode the worker's cycle markers and interrupt intervals for one command."""

import struct


RECORD = struct.Struct("<111I")
CLOCK = struct.Struct("<5I")
DISPATCH = struct.Struct("<13I")
STARTUP = struct.Struct("<2I")
TAIL = struct.Struct("<I")
RECORD_SIZES = (RECORD.size, RECORD.size + CLOCK.size, RECORD.size + CLOCK.size + DISPATCH.size,
                RECORD.size + CLOCK.size + DISPATCH.size + STARTUP.size,
                RECORD.size + CLOCK.size + DISPATCH.size + STARTUP.size + TAIL.size)


def summarize(data, preview, hz):
    if len(data) not in RECORD_SIZES:
        raise ValueError("unknown preview phase record layout")
    command, image, start, decoded, encoded, loaded, count, *tail = RECORD.unpack_from(data)
    dispatch = {}
    if len(data) >= RECORD_SIZES[2]:
        epoch, sequence, tick_hz, _, mask, *ticks = DISPATCH.unpack_from(data, RECORD.size + CLOCK.size)
        if (epoch, sequence) != (preview["epoch"], preview["command"]) or not tick_hz:
            raise ValueError("dispatch timeline belongs to a different latch or lacks a clock")
        labels = ["acquired", "decoded", "accepted", "staging"] + [f"can{i}_txbar" for i in range(4)]
        if len(data) >= RECORD_SIZES[3]:
            ticks.extend(STARTUP.unpack_from(data, RECORD_SIZES[2]))
            labels.extend(("gateway", "startup_checked"))
        if len(data) == RECORD_SIZES[4]:
            ticks.extend(TAIL.unpack_from(data, RECORD_SIZES[3]))
            labels.append("tail_fill_begin")
        dispatch["from_latch_us"] = {label: ticks[i] * 1e6 / tick_hz for i, label in enumerate(labels)
                                     if mask & (1 << i)}
        dispatch["all_three_within_60_us"] = all(mask & (1 << i) and ticks[i] * 1000000 <= 60 * tick_hz
                                                  for i in (5, 6, 7))
    if preview["decision"] in ("not_seen", "not_prepared"):
        return {"measured": False, "reason": preview["decision"], **dispatch}
    if (command, image) != (preview["command"], preview["image_sequence"]):
        raise ValueError("preview phases do not identify the selected command")
    if count > 32:
        raise ValueError("preview IRQ trace overflow")

    def relative(tick):
        return ((tick - start + 2**31) & 0xffffffff) - 2**31

    boundaries = [0, relative(decoded), relative(encoded), relative(loaded)]
    if sorted(boundaries) != boundaries or not 0 < boundaries[-1] < hz // 100:
        raise ValueError("invalid preview phase boundaries")
    intervals = []
    for i in range(count):
        source, begin, end = tail[8 + 3*i:11 + 3*i]
        begin, end = relative(begin), relative(end)
        if source >= 11 or source in (4, 5) or end < begin:
            raise ValueError("invalid interrupt interval")
        intervals.append((begin, end))
    intervals.sort()

    def measure(left, right):
        # Count the union inside this phase, not the sum of nested handlers.
        irq = 0
        cursor = left
        for begin, end in intervals:
            end = min(end, right)
            irq += max(0, end - max(cursor, begin))
            cursor = max(cursor, end)
        wall = right - left
        return dict(wall_us=wall * 1e6 / hz, irq_body_us=irq * 1e6 / hz,
                    remaining_us=(wall - irq) * 1e6 / hz)

    phases = {name: measure(left, right) for name, left, right in
              zip(("copy_decode", "encode_devices", "preload"), boundaries, boundaries[1:])}
    writes = {}
    for bus in range(4):
        begin, end = tail[2*bus:2*bus + 2]
        if begin or end:
            begin, end = relative(begin), relative(end)
            if not boundaries[2] <= begin <= end <= boundaries[3]:
                raise ValueError("CAN write outside preload phase")
            writes[bus] = measure(begin, end)
    result = dict(measured=True, command=command, image_sequence=image, phases=phases,
                  format_and_write_by_bus=writes, total=measure(0, boundaries[-1]), irq_intervals=count)
    if len(data) > RECORD.size:
        samples, direct, cycles, span, machine_hz = CLOCK.unpack_from(data, RECORD.size)
        if not machine_hz or direct > samples or cycles > boundaries[2] - boundaries[1]:
            raise ValueError("inconsistent preview timestamp measurements")
        result["device_timestamps"] = dict(samples=samples, direct_reads=direct, derived=samples - direct,
                                           wall_us=cycles * 1e6 / hz, anchor_span_us=span * 1e6 / machine_hz)
    return {**result, **dispatch}
