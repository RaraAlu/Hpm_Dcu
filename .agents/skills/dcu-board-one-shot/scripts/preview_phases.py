"""Decode the worker's cycle markers and interrupt intervals for one command."""

import struct


RECORD = struct.Struct("<111I")
CLOCK = struct.Struct("<5I")
DISPATCH = struct.Struct("<13I")
STARTUP = struct.Struct("<2I")
TAIL = struct.Struct("<I")
WAKE = struct.Struct("<10I")
GAP = struct.Struct("<78I")  # Six header words and 24 (kind, begin, end) events.
RECORD_SIZES = (RECORD.size, RECORD.size + CLOCK.size, RECORD.size + CLOCK.size + DISPATCH.size,
                RECORD.size + CLOCK.size + DISPATCH.size + STARTUP.size,
                RECORD.size + CLOCK.size + DISPATCH.size + STARTUP.size + TAIL.size)
RECORD_SIZES += (RECORD_SIZES[-1] + WAKE.size,)
RECORD_SIZES += (RECORD_SIZES[-1] + 2 * GAP.size,)
PATH_NAMES = ("acquired", "matched", "gateway", "clock", "lease", "bus_health",
              "state_step", "startup_checked", "session_checked", "accepted",
              "timeouts_checked", "planned", "heads_staged", "can0_txbar", "can1_txbar",
              "can2_txbar", "can3_txbar")
PATH = struct.Struct(f"<{2 + len(PATH_NAMES) + 3 * 24}I")
RECORD_SIZES += (RECORD_SIZES[-1] + PATH.size,)


def admission_path(data, hz):
    mask, *words = PATH.unpack_from(data, RECORD_SIZES[6])
    count, *events = words[len(PATH_NAMES):]
    if not mask & 1 or count > 24:
        return {"measured": False, "reason": "missing acquisition or IRQ trace overflow"}

    def elapsed(t):
        return ((t - words[0] + 2**31) & 0xffffffff) - 2**31

    irq_names = ("Sync0", "PDI", "ECAT_1ms", "GPTMR2", None, None, "MCAN0",
                 "MCAN1", "MCAN2", "MCAN3", "MTIMER")
    intervals = []
    for i in range(count):
        source, a, b = events[3*i:3*i+3]
        if source >= len(irq_names) or not irq_names[source] or elapsed(b) < elapsed(a):
            raise ValueError("invalid dispatch IRQ interval")
        intervals.append((elapsed(a), elapsed(b), irq_names[source]))
    marks = [(name, elapsed(words[i])) for i, name in enumerate(PATH_NAMES) if mask & (1 << i)]
    segments = {}
    for (a, left), (b, right) in zip(marks, marks[1:]):
        if not 0 <= left <= right <= hz // 100:
            raise ValueError("invalid dispatch CPU boundaries")
        cursor, covered = left, 0
        sources = set()
        for begin, end, source in sorted(intervals):
            if begin < right and end > left:
                sources.add(source)
                covered += max(0, min(right, end) - max(cursor, begin))
                cursor = max(cursor, end)
        segments[f"{a}_to_{b}"] = dict(wall_us=(right-left)*1e6/hz, irq_body_us=covered*1e6/hz,
                                       remaining_us=(right-left-covered)*1e6/hz, sources=sorted(sources))
    return {"measured": True, "segments": segments}


def notify_gap(data, epoch, hz):
    tag, start, end, phase, current, count, *events = GAP.unpack_from(
        data, RECORD_SIZES[5] + (epoch & 1) * GAP.size)
    if tag != epoch or not end or count > 24:
        return {"measured": False, "reason": "no complete same-epoch interval" if count <= 24 else "event overflow"}
    phases = ("wait_or_notify_call", "wake_clock", "pdo", "preview", "handoff", "idle_gateway",
              "al_entry", "al_timer", "al_main", "al_recovery", "housekeeping", "bus0", "bus1", "bus2", "bus3")
    irqs = ("Sync0", "PDI", "ECAT_1ms", "GPTMR2", None, None, "MCAN0", "MCAN1", "MCAN2", "MCAN3", "MTIMER")
    span = (end - start) & 0xffffffff
    if span > hz // 100 or phase >= len(phases) or current > 1:
        raise ValueError("invalid worker notification trace")

    def clip(t):
        return max(0, min(span, ((t - start + 2**31) & 0xffffffff) - 2**31))

    irq = []
    changes = []
    cuts = {0, span}
    for i in range(count):
        kind, a, b = events[3*i:3*i+3]
        a, b = clip(a), clip(b)
        if kind < len(irqs) and irqs[kind] and a <= b:
            irq.append((a, b, irqs[kind]))
        elif 16 <= kind < 16 + len(phases) or kind in (48, 49):
            changes.append((a, i, kind))
        else:
            raise ValueError("invalid wake gap event")
        cuts.update((a, b))
    initial = phases[phase] if current else "not_worker"
    totals = {}
    points = sorted(cuts)
    for left, right in zip(points, points[1:]):
        for stamp, _, kind in sorted(changes):
            if stamp == left:
                if kind >= 48:
                    current = kind - 48
                else:
                    phase = kind - 16
        # Nested IRQ bodies get one owner. Context/worker labels are elapsed
        # residuals outside instrumented bodies, not pure on-CPU execution.
        covering = [(b-a, name) for a, b, name in irq if a <= left and right <= b]
        owner = ("irq:" + min(covering)[1]) if covering else (phases[phase] if current else "not_worker")
        totals[owner] = totals.get(owner, 0) + right - left
    return {"measured": True, "epoch": epoch, "at_notify": initial, "wall_us": span * 1e6 / hz,
            "exclusive_us": {key: value * 1e6 / hz for key, value in totals.items()}}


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
        if len(data) >= RECORD_SIZES[4]:
            ticks.extend(TAIL.unpack_from(data, RECORD_SIZES[3]))
            labels.append("tail_fill_begin")
        dispatch["from_latch_us"] = {label: ticks[i] * 1e6 / tick_hz for i, label in enumerate(labels)
                                     if mask & (1 << i)}
        dispatch["all_three_within_60_us"] = all(mask & (1 << i) and ticks[i] * 1000000 <= 60 * tick_hz
                                                  for i in (5, 6, 7))
        if len(data) >= RECORD_SIZES[5]:
            wake_mask, *wake_ticks = WAKE.unpack_from(data, RECORD_SIZES[4])
            names = ("request", "irq_ack", "notify", "task", "service", "config_begin",
                     "config_end", "ssc_end", "fault_check_end")
            dispatch["wake_from_latch_us"] = {name: wake_ticks[i] * 1e6 / tick_hz if wake_mask & (1 << i) else None
                                              for i, name in enumerate(names)}
        if len(data) >= RECORD_SIZES[6]:
            dispatch["notify_gap"] = notify_gap(data, epoch, hz)
            dispatch["preceding_notify_gap"] = notify_gap(data, (epoch - 1) & 0xffffffff, hz)
        if len(data) >= RECORD_SIZES[7]:
            dispatch["admission_path"] = admission_path(data, hz)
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
