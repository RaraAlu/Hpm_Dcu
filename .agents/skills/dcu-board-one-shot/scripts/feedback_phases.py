"""Attribute feedback service time on one HPM command; queue waits use the PDO trace."""

import struct


HEAD = struct.Struct("<3I")
MOTOR = struct.Struct("<7I")
IRQ = struct.Struct("<3I")
MOTORS, IRQS = 32, 96
SIZE = HEAD.size + MOTORS * MOTOR.size + IRQS * IRQ.size


def first_selection(samples, verdict, batch_return, owners_bound):
    """Clip send-tail markers to the first feedback's actual wait, not the whole batch."""
    result = dict(batch_return_us=batch_return, owners_bound_us=owners_bound, measured=False)
    rows = [(m, s) for m, s in zip(verdict["axes"], struct.iter_unpack("<17I", samples))
            if s[0] == verdict["command"] and m["dequeue_begin"] is not None and s[15]]
    if not rows or not batch_return or not owners_bound:
        return result
    motor, sample = min(rows, key=lambda row: row[0]["dequeue_begin"])
    sync = verdict["sync0_us"]
    returned, bound, selected = [(t-sync) & 0xffffffff for t in (batch_return, owners_bound, sample[15])]
    enqueued, dequeue = motor["enqueued"], motor["dequeue_begin"]
    if not (returned <= bound <= selected <= dequeue < 2000 and enqueued <= selected):
        return result
    result.update(measured=True, can_id=motor["can_id"], bus=motor["bus"],
                  enqueue_to_select_us=selected-enqueued, before_batch_return_us=max(0, returned-enqueued),
                  owner_registration_overlap_us=max(0, bound-max(returned, enqueued)),
                  after_registration_us=selected-max(bound, enqueued), select_to_dequeue_us=dequeue-selected)
    return result


def queue_breakdown(samples, verdict, bus, can_id):
    """Partition one observed queue wait, clipping other records at its endpoints."""
    rows = []
    sync = verdict["sync0_us"]
    for motor, sample in zip(verdict["axes"], struct.iter_unpack("<17I", samples)):
        if sample[0] != verdict["command"] or not all(sample[i] for i in (15, 11, 12, 13, 14, 6)):
            raise ValueError("missing queue timeline for selected command")
        times = [(sample[i] - sync) & 0xffffffff for i in (15, 11, 12, 13, 14, 6)]
        if times != sorted(times):
            raise ValueError("feedback timestamps out of order")
        rows.append((times, motor["bus"], motor["can_id"]))
    target = next(m for m in verdict["axes"] if (m["bus"], m["can_id"]) == (bus, can_id))
    lo, hi = target["enqueued"], target["dequeue_begin"]
    rows.sort()
    labels = ("select_to_dequeue", "dequeue", "route_before_decode", "decode", "stage", "between_frames")
    totals = dict.fromkeys(labels, 0)
    work = []
    for i, (times, c, ident) in enumerate(rows):
        next_start = rows[i+1][0][0] if i+1 < len(rows) else times[-1]
        if next_start < times[-1]:
            raise ValueError("overlapping worker records")
        ends = times[1:] + [next_start]
        for label, a, b in zip(labels, times, ends):
            start, end = max(a, lo), min(b, hi)
            if start < end:
                work.append(dict(bus=c, can_id=ident, phase=label, start_us=start, end_us=end))
                totals[label] += end - start
    return dict(command=verdict["command"], bus=bus, can_id=can_id, enqueue_us=lo, dequeue_us=hi,
                wait_us=hi-lo, phases_us=totals, uncovered_us=hi-lo-sum(totals.values()), intervals=work)


def summarize(data, verdict, epoch, hz, names, sm3=None):
    if len(data) != SIZE or hz <= 0:
        raise ValueError("invalid feedback trace size or clock")
    tag, command, count = HEAD.unpack_from(data)
    result = {"epoch": tag, "command": command, "cpu_hz": hz}
    if not tag or count > IRQS:
        return {**result, "measured": False, "reason": "no feedback trace" if not tag else "IRQ overflow"}
    if (tag, command) != (epoch, verdict["command"]):
        raise ValueError("feedback trace does not belong to the selected latch")
    irq_data = data[HEAD.size + MOTORS * MOTOR.size:]
    intervals = list(IRQ.iter_unpack(irq_data))[:count]
    if any(kind >= len(names) or kind in (4, 5) for kind, _, _ in intervals):
        raise ValueError("invalid feedback IRQ source")

    def segment(start, stop):
        span = (stop - start) & 0xffffffff
        if span > hz // 100:
            raise ValueError("invalid feedback cycle markers")
        parts = []
        for source, begin, end in intervals:
            a = ((begin - start + 2**31) & 0xffffffff) - 2**31
            b = a + ((end - begin) & 0xffffffff)
            if min(b, span) > max(a, 0):
                parts.append((max(a, 0), min(b, span), names[source]))
        covered = cursor = 0
        for a, b, _ in sorted(parts):
            covered += max(0, b - max(cursor, a))
            cursor = max(cursor, b)
        return dict(wall_us=span*1e6/hz, irq_body_us=covered*1e6/hz,
                    remaining_us=(span-covered)*1e6/hz, sources=sorted({p[2] for p in parts}))

    if sm3 is not None:
        sm_epoch, sm_command, mask, *ticks = struct.unpack("<9I", sm3)
        assembly = {"measured": False, "mark_mask": mask}
        if mask:
            if (sm_epoch, sm_command) != (tag, command):
                raise ValueError("SM3 markers do not match the feedback epoch")
            labels = ("entry_checks", "gateway_finish", "board", "channels", "tail")
            assembly.update({label: segment(ticks[i], ticks[i+1]) for i, label in enumerate(labels)
                             if (mask >> i) & 3 == 3})
            if mask == 63:
                assembly.update(measured=True, total=segment(ticks[0], ticks[-1]))
        result["sm3_assembly"] = assembly

    by_motor = {}
    for i in range(MOTORS):
        bus, ident, mask, start, enter, leave, end = MOTOR.unpack_from(data, HEAD.size + MOTOR.size*i)
        if not mask:
            continue
        if (bus, ident) in by_motor:
            raise ValueError("duplicate feedback trace")
        phases = {}
        if mask == 15:
            phases = {"before_driver": segment(start, enter), "driver_decode": segment(enter, leave),
                      "after_driver": segment(leave, end)}
        if mask & 9 == 9:
            phases["consume_feedback"] = segment(start, end)
        by_motor[bus, ident] = phases

    motors = []
    for row in verdict["axes"]:
        def delta(a, b):
            return row[b] - row[a] if row[a] is not None and row[b] is not None else None
        motors.append(dict(bus=row["bus"], can_id=row["can_id"], queue_us=delta("enqueued", "dequeue_begin"),
                           dequeue_end_to_stage_us=delta("dequeue_end", "staged"),
                           phases=by_motor.get((row["bus"], row["can_id"]))))
    return {**result, "measured": True, "irq_intervals": count, "motors": motors}
