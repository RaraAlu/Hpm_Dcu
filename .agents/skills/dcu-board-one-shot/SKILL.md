---
name: dcu-board-one-shot
description: WG3 DCU 台架的 HPM 受保护烧录、J-Link 烧录失败排查、500 Hz 十三轴全零 MIT 单拍验收与步骤 0 诊断。也可离线判读已有证据；不用于正常运动或长测。
---

# DCU 烧录与单拍验收

在 `Dcu_dev` 根目录执行。默认烧录交付状态是 **HPM 运行、从站 PREOP、RK 主站可以直接读 SDO**；不需要启动 DriverModule 或发 MIT。“测一拍”才进入单拍验收；“看结果”只读已有文件。不要用单拍工具的 `run --flash` 代替烧录交付，它会继续发命令。

## 仅烧录

确认本次台架动力已隔离、允许复位和烧录；只读确认 RK 主站 Idle/inactive，没有其他台架任务或调试器占用。核对目标板、预设和待写 ELF 的 SHA-256。台架操作在专用本机 tmux pane 执行并读取文本回显。

以下示例写入**已经核对过的步骤 0 诊断 ELF**；生产版选 `hpm-release`。没有现成的同次构建产物时，先构建选定预设，不凭文件名猜固件。

```bash
python3 scripts/dcu.py debug-server --flash-first --preset hpm-release-irq-profile --skip-build --confirm-target RESET_TARGET
```

1. **确认写入和回读。** 等待本次事务的 `DCU_DEBUG_READY`，确认事务快照与指定 ELF 的 SHA-256 相同，固件校验通过，64 KiB SII 和 8 KiB 启动编号日志与各自的写前备份一致。此时 CPU 仍暂停。若该 ELF 已成功烧录，只因上次停在 `reset halt`，省略 `--flash-first`，校验已装镜像即可，不重刷。
2. **启动并释放调试器。** 在另一 pane 连接本次服务端，使用本次事务的 `image.elf`。清除默认断连暂停钩子后启动，避免 GDB 一退出 CPU 又暂停：

   ```bash
   scripts/gdb.sh -q -batch "$audit_dir/image.elf" \
     -ex 'target remote localhost:3333' \
     -ex 'monitor hpm5e00.cpu0 configure -event gdb-attach {}' \
     -ex 'monitor hpm5e00.cpu0 configure -event gdb-detach {}' \
     -ex 'monitor reset run' -ex disconnect
   ```

   `audit_dir` 取本次受保护入口打印的事务目录。确认 GDB 正常退出，再关闭本次启动的 debug-server，不额外复位。
3. **从主站证明可读。** 在目标 RK 上用 `/opt/etherlab/bin/ethercat` 确认 master 仍为 Idle/inactive、目标从站为 PREOP，再实际执行 `upload -p0 -t uint32 0x2100 4` 和 `upload -p0 -t uint32 0x2100 5`。两次均成功且 Profile ID、revision 与同次构建契约一致才算交付。仅看到从站、PREOP 或 `DCU_DEBUG_READY` 都不等于邮箱可读。读不到时分别报告“写入已验证”和“主站读取未通过”，不要为验证而进 OP、发 MIT 或重刷。

只有明确要求保持暂停时，才用 `scripts/dcu.py flash` 完成写入后留在 `reset halt`，并注明未验证主站读取。

### 烧录中断

- 先读本次事务目录的 `transaction.cfg`、实际 OpenOCD 日志和备份文件。配置列出的是计划，不是已执行记录。分清是备份前失败、写前保护拒绝，还是已开始擦写但未完成校验。后者或阶段不明，按板上镜像未知处理，不盲目补刷或启动。
- 识别 TAP 后仍报 `failed to halt`、工作区分配失败或 OpenOCD 崩溃，不据此判定 Flash 损坏。若证据明确尚未擦写，且用户要求继续恢复烧录，可在确认无占用后，给受保护烧录入口加 `--backup-before-reset`，验证能否先暂停并备份。它仍是烧录命令，不是只读探测。每次尝试对应一个明确假设，不循环重试。
- 如果此模式在复位后只报启动日志变化，保留失败事务；对照[日志格式与升级规则](../../../docs/当前说明/启动编号日志初始化与烧录保留.md)，核实 SII 未变，日志差异仅是下一合法槽追加连续的 `GID1` 编号及对应反码。**只有能解释全部差异，且不要求跨复位保留原样时**，才可改用标准升级顺序：复位后重新备份当前状态，仍执行全部写前、写后校验。其他差异停止排查；不回写旧编号、不整片擦除、不跳过保护。

## 单拍验收

仅在明确授权本次一拍、已确认动力隔离并允许复位/暂停时执行。全零 MIT 是测试命令，不是停机手段。确认目标 RK、仓库及已有的生产 DriverModule 和 ROS Humble 环境；本流程不部署 RK 软件。

```bash
python3 .agents/skills/dcu-board-one-shot/scripts/board_once.py run \
  --rk wg3_1 --rk-repo /home/zkbot/rob_dev/wg3_deploy --confirm-isolated \
  --preset hpm-release-irq-profile
```

若已确认诊断 ELF 烧录成功并停在 `reset halt`，获准单拍后在上例加 `--start-halted`：先校验并启动已写入的固件，再核对在线映射。此模式不能加 `--flash` 或 `--build`；不能用它绕过未知板卡状态。

生产单拍选 `hpm-release`。已烧录就不加 `--flash`；工具仍会校验同一 ELF 并复位。仅当烧录和单拍都获授权时才合用 `--flash`。步骤 0 使用诊断预设，PREOP 在线 Profile、双向映射和基准样本通过后才发一拍。区分 `preop.json` 的基础操作、`irq.json` 的同拍中断与 SM3 耗时，以及 `verdict.json` 的 N+1 验收，不能相互替代。

验证 SM3 分段直写时，诊断预设增加 `--direct-sm3`。RK 记录业务命令 N 的线上 LRW N+1 返回的完整输入映像，不用后续拍补样。`verdict.json` 的 `direct_sm3` 分别报告提前写入字节、HPM 严格提交、线上确认序号和逐字节差异；未取得本拍提交参考时差异为 null，不表示一致。失败不重发。

单拍通过须同时满足：只发布一次、启动与布局标识未变、13 轴 TX 完成计数各 +1、各轴本拍反馈因果成立且及时写入、严格 SM3 在截止前完成、RK 在 N+1 读到本命令序号与完整 fresh mask。逐轴报告计数与及时写入数；WKC 正常不能替代新反馈。单拍失败、发布结果未知或证据不全都不重发、不转长测、不为取证而重新复位。核对 RK Idle/inactive 和从站 PREOP 后结束。

### 发令前的十拍空回环

RK 探针使用原 CMake 链接命令和已有生产目标文件：先在临时目录重链接并核对与生产 `libpkg.so` 的 SHA-256，再仅为测试包包装七个 IgH 调用，包括实际发送和处理已返帧。不覆盖部署文件。按线上 LRW 编号：发送 N 携带命令 N，返回的同一帧不可能包含随后 Sync0 的结果；只接受返回 LRW N+1 中对 N 的确认，晚到 N+2 不计。准备发 MIT 时最后已返回的帧是 MIT−1，它确认 MIT−2；门槛取此前连续十个已经完成的空回环，不能把仍在途的命令算进去。

PREOP 基准和在线双向映射通过后，在 500 Hz OP 下先跑连续十拍空 PDO。测试探针只在本次 RK 进程中观察生产 IgH 调用，不修改 PDO，不额外发包。每拍必须是电机未使能、无电机命令，WKC 完整且为 3；下一拍 SM3 必须确认上一拍 SM2 的命令序号，且发布序号逐拍加一。等待 ROS 回调、睡眠 20 ms 或读取同一份反馈十次均不计数。

满足十拍才允许发布一次十三电机全零 MIT；从放行到实际提交之间继续逐拍检查，保存紧贴 MIT 的最后十拍。任一拍不合格立即停止，不重新凑十拍，不重发 MIT。诊断预设用 HPM 锁存记录按序号核对，写入 `warmup.json`：逐拍给出 SM2 提前量和锁存至任务取命令耗时。SM2 锁存时就绪即可，不设固定提前量。空回环验证周期链路，不替代 MIT 本拍三路 CAN 首帧各自 ≤60 µs 和十三电机 N+1 验收，也不是长期抖动测试。

## 离线判读

每次 `run` 结束（包括发令前 STOP）自动在本次证据目录生成 **`timing.html` 时序占用表**。汇报时直接链接它，指出超预算的测点、最长实测分段及没有完成测点的阶段。表格不改变退出码或验收判定；不要把逐轴等待、IRQ 子项、PREOP 基准相加当作 CPU 时间。

历史证据只生成时序表，不连接设备、不重测：

```bash
python3 .agents/skills/dcu-board-one-shot/scripts/timing_report.py <evidence-dir>
```

```bash
python3 .agents/skills/dcu-board-one-shot/scripts/board_once.py report <evidence-dir>
```

旧记录缺布局时用 `--layout <同次构建的布局 JSON>`。报告只读本地文件：退出码 0 为 PASS，1 为实测 FAIL，2 为证据不足或 STOP。没有 HPM 时间戳不等于 CAN 线上没有回包。
