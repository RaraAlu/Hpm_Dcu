"""Render an offline, self-contained timing table for one board_once evidence directory."""

import argparse
import json
import re
import sys
from contextlib import contextmanager
from html import escape
from pathlib import Path


def read_json(run, name):
    path = run / name
    return json.loads(path.read_bytes()) if path.exists() else {}


def fmt(number):
    return "—" if number is None else f"{number:,.2f}"


def delta(end, start):
    return end - start if end is not None and start is not None and end >= start else None


def table(caption, headers, rows):
    head = "".join(f'<th scope="col">{escape(s)}</th>' for s in headers)
    body = "".join("<tr>" + "".join(f"<td>{cell}</td>" for cell in row) + "</tr>" for row in rows)
    return (f'<section><h2>{escape(caption)}</h2><div class="scroll"><table><thead><tr>{head}</tr>'
            f'</thead><tbody>{body}</tbody></table></div></section>')


def bar(value, peak):
    if value is None:
        return "—"
    width = 100 * value / peak if peak else 0
    return f'<span class="meter"><i style="width:{min(width, 100):.2f}%"></i></span>{fmt(value)}'


def budget(value, limit):
    if value is None:
        return "缺测"
    if value > limit:
        return f'<strong class="bad">超出 {fmt(value - limit)}</strong>'
    return f'<span class="ok">余 {fmt(limit - value)}</span>'


def tables(run, v):
    seq = v["command"]
    irq = read_json(run, "irq.json")
    phases = read_json(run, "preview-phases.json")
    feedback = read_json(run, "feedback-phases.json")
    for doc, key in ((irq, "sequence"), (phases, "command"), (feedback, "command")):
        if doc and doc.get(key) != seq and (doc.get(key) is not None or doc.get("measured", True)):
            raise ValueError("测点命令序号不一致，不合并证据")
    if irq and irq.get("sync_us") != v["sync0_us"]:
        raise ValueError("中断统计与本拍 Sync0 不一致")
    if irq and feedback and feedback.get("epoch") not in (None, irq["epoch"]):
        raise ValueError("反馈分段不属于本拍 epoch")

    axes = v["axes"]
    cutoff = v["cutoff_us"]
    marks = phases.get("from_latch_us", {})
    heads = [marks.get(f"can{i}_txbar") for i in (1, 2, 3)]
    peak_head = max(heads) if all(t is not None for t in heads) else None
    staged = [a["staged"] for a in axes if a.get("staged") is not None]
    last = max(staged) if axes and len(staged) == len(axes) else None
    end = v.get("strict_sm3_end_us") if v["strict_sm3_count"] else None
    strict_status = budget(end, cutoff) if end is not None else (
        '<strong class="bad">未发布</strong>' if not v["strict_sm3_count"] else "缺测")
    durations = [delta(a.get("staged"), a.get("dequeue_end")) for a in axes]
    measured = [d for d in durations if d is not None]
    longest = max(measured, default=None)
    yield table("截止与余量", ["测点", "实际 / µs", "目标 / µs", "与目标的距离"], [
        ("锁存 → 三路首帧 TXBAR（最晚）", fmt(peak_head), "60", budget(peak_head, 60)),
        (f'出队完成 → 单轴写入（已测 {len(measured)}/{len(axes)}，超过目标 {sum(d > 30 for d in measured)}）',
         fmt(longest), "30", budget(longest, 30)),
        (f'Sync0 → 全部反馈完成暂存（按时 {v["axes_on_time"]}/{len(axes)}）',
         fmt(last), str(cutoff), budget(last, cutoff)),
        ("Sync0 → 严格 SM3 发布", fmt(end), str(cutoff), strict_status),
    ])

    points = [("锁存 → 任务取得命令", "acquired"), ("取得 → 解码/匹配", "decoded"),
              ("解码/匹配 → 进入网关", "gateway"), ("进入网关 → 启动检查完成", "startup_checked"),
              ("启动检查 → 命令受理", "accepted"), ("命令受理 → 批量暂存入口", "staging"),
              ("暂存入口 → CAN1 首帧", "can1_txbar"), ("CAN1 → CAN2 首帧", "can2_txbar"),
              ("CAN2 → CAN3 首帧", "can3_txbar")]
    rows = []
    previous = 0
    for label, key in points:
        current = marks.get(key)
        rows.append((label, delta(current, previous), current))
        previous = current
    peak = max((d for _, d, _ in rows if d is not None), default=0)
    span = marks.get("can3_txbar")
    yield table("首帧路径", ["相邻测点", "分段墙钟 / µs", "占锁存至 CAN3", "距锁存 / µs"],
                [(s, bar(d, peak), f"{100*d/span:.1f}%" if d is not None and span else "—", fmt(t))
                 for s, d, t in rows])

    details = {(m["bus"], m["can_id"]): m for m in feedback.get("motors", [])}
    costs = []
    for axis in axes:
        key = axis["bus"], axis["can_id"]
        decoder = details.get(key, {}).get("phases", {}).get("driver_decode", {})
        queue = delta(axis.get("dequeue_begin"), axis.get("enqueued"))
        processing = delta(axis.get("staged"), axis.get("dequeue_end"))
        costs.append((key, queue, processing, decoder, axis.get("staged")))
    costs.sort(key=lambda row: (row[2] is not None, row[2] or 0), reverse=True)
    peak = max((p for _, _, p, _, _ in costs if p is not None), default=0)
    leads = []
    segments = [(d, s) for s, d, _ in rows if d is not None]
    if segments:
        d, s = max(segments)
        leads.append(("首帧最长分段", s, fmt(d), "墙钟区间，可能包含 IRQ"))
    waits = [(q, b, i) for (b, i), q, *_ in costs if q is not None]
    if waits:
        q, b, i = max(waits)
        leads.append(("最久等待出队", f"CAN{b} / {i}", fmt(q), "先定位等待期间 CPU 在处理什么；不是可直接省掉的时间"))
    if peak:
        (b, i), _, _, dec, _ = costs[0]
        occupied = f'；其中 {fmt(dec["irq_body_us"])} µs 与已测 IRQ 重叠' if dec.get("irq_body_us") is not None else ""
        decode = f'驱动解码 {fmt(dec["wall_us"])} µs{occupied}' if dec.get("wall_us") is not None else "没有驱动细分样本"
        leads.append(("最慢单轴处理", f"CAN{b} / {i}", fmt(peak), decode))
    if leads:
        yield table("优先排查", ["现象", "位置", "实测 / µs", "如何解读"], leads)
    yield table("逐轴反馈 · 按出队完成至写入降序", ["总线 / ID", "排队 / µs", "出队完成 → 暂存 / µs",
                "目标 30 µs", "其中：驱动解码", "解码内 IRQ", "距 Sync0 写入 / µs"],
                [(f"CAN{b} / {i}", fmt(q), bar(p, peak), budget(p, 30), fmt(dec.get("wall_us")),
                  fmt(dec.get("irq_body_us")), fmt(t)) for (b, i), q, p, dec, t in costs])

    direct = v.get("direct_sm3")
    if direct:
        yield (f'<p>SM3 分段直写：{int(direct["staged_fragments"])} 段，已提前写入 '
               f'{int(direct["early_bytes"])} / {int(direct["size_bytes"])} B；'
               f'最终交接：{"已提交" if direct["committed"] else "未提交"}。</p>')
    yield table("严格 SM3 · 仅本拍", ["阶段", "墙钟 / µs", "判读"], [
        ("组装 TxPDO", fmt(irq.get("strict_prepare_us")), "仅计已完成的组装"),
        ("写入 ESC 至完成", fmt(irq.get("strict_esc_write_us")),
         "无完成测点不代表未开始写，也不能推算拷贝耗时"),
        ("最后一轴暂存 → 发布", fmt(delta(end, last)), "包括组装、调度和 ESC 写入；不是纯拷贝"),
    ])
    sources = irq.get("sources", {})
    if sources:
        totals = [(name, row, row["count"] * (row["mean_us"] or 0)) for name, row in sources.items()]
        peak = max(total for _, _, total in totals)
        yield table("中断 · 含抢占，不与主路径相加", ["中断源", "次数", "累计墙钟 / µs", "单次均值 / µs"],
                    [(escape(name) + ("（子项）" if name.startswith("GPTMR2_") else ""), str(row["count"]),
                      bar(total, peak), fmt(row["mean_us"]))
                     for name, row, total in sorted(totals, key=lambda item: -item[2])])


def render(run, stopped=False):
    if not run.is_dir():
        raise ValueError("证据目录不存在")
    v = read_json(run, "verdict.json")
    status = escape(str(v.get("verdict", "STOP / 无判定")))
    caption = f'命令 {v["command"]} · N+1 受理 {v["accepted_n1"]} · fresh {escape(v["fresh_mask"])}' if v else ""
    if v:
        body = "".join(tables(run, v))
    else:
        log = run / "one-shot.log"
        lines = log.read_text(errors="replace").splitlines() if log.exists() else []
        signals = [escape(line) for line in lines if re.match(
            r"^(application_publications |warmup_stop |RK one-shot stopped:)", line)]
        body = "<section><h2>无完整单拍判定</h2><p>" + "<br>".join(signals or ["缺少 verdict.json"]) + "</p></section>"
    if stopped:
        body = "<p>采集流程已停止；下列已保存数据不代表整轮验收通过。</p>" + body
    names = ["verdict.json", "preview-phases.json", "feedback-phases.json", "irq.json", "warmup.json",
             "preop.json", "one-shot.log", "final-state.log"]
    links = " · ".join(f'<a href="{n}">{n}</a>' for n in names if (run / n).is_file())
    css = Path(__file__).with_name("timing_report.css").read_text()
    page = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>DCU 单拍时序 · {status}</title>
<style>{css}</style><main><header><small>WG3 / DCU · {escape(run.name)}</small>
<h1>单拍时序占用表</h1><p><b class="{'ok' if status == 'PASS' else 'bad'}">PDO {status}</b>　{caption}</p></header>
{body}<footer>条长在本表内按最长实测耗时归一，不是 CPU 占用率。排队可与其他轴处理重叠；解码和 IRQ 是子项。— 表示无同拍完成测点。<p>{links}</p></footer></main></html>"""
    out = run / "timing.html"
    out.write_text(page, encoding="utf-8")
    return out


@contextmanager
def after_run(run):
    completed = False
    try:
        yield
        completed = True
    finally:
        try:
            print(f"Timing: {render(run, stopped=not completed)}", flush=True)
        except Exception as exc:
            # Presentation must never replace the original hardware verdict or error.
            print(f"Timing report unavailable: {exc}", file=sys.stderr)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    print(render(args.directory))
