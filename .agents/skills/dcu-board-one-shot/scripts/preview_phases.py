"""Decode the worker's cycle markers and interrupt intervals for one command."""

import struct


RECORD = struct.Struct("<111I")


def summarize(data, preview, hz):
    command, image, start, decoded, encoded, loaded, count, *tail = RECORD.unpack(data)
    if preview["decision"] in ("not_seen", "not_prepared"):
        return {"measured": False, "reason": preview["decision"]}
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
    return dict(measured=True, command=command, image_sequence=image, phases=phases,
                format_and_write_by_bus=writes, total=measure(0, boundaries[-1]), irq_intervals=count)
