# 项目约定

## 长期设计原则：在 RK 上用 Profile 配置外设

**同一份 HPM 固件、同一份 RK 主站程序，只改 RK 上的 Profile，就应能配置不同的外设组合。** 对已支持的设备类型，增减设备数量、调整 CAN 路由或选择周期收发内容，都不应要求重新编译 HPM 固件或 RK 主站程序、重新烧录 HPM，也不应要求手工修改 PDO 索引或字节偏移。后续设计、实现和审查均以此为准。

## 调测

- **只在 Git 的输出会影响下一步决策时运行 Git 命令。** 改代码前按需检查相关路径，避免覆盖已有改动；台架排障优先看板上状态、日志和测量值，不用 `git status` 或 `git diff` 检查进度。相关文件和暂存区没有变化时，复用上次结果，不换参数重复查看同一差异。需要比较版本、执行规定的同步检查或准备已授权的提交时，再按相应范围核对。
- **项目文档统一存放在根目录 `docs/`。** 根目录的 `README.md` 和 `AGENTS.md` 保留为入口；新增或移动文档时更新[文档索引](docs/文档索引.md)。
- **Ubuntu 只编译，不跑宿主回归。** 生产固件使用 `python3 scripts/dcu.py build --preset hpm-release`。编译不用接板。
- **J-Link 烧录，HPM 接电机，RK 跑主站。** HPM 是 EtherCAT 从站，通过 CAN FD 接电机；RK3588 用 IgH 和 `DriverModule` 跑 EtherCAT 周期。
- **烧录、回读或调试前，先确认动力隔离。** 用 `scripts/dcu.py` 的受保护入口，保留 SII 和启动编号日志。`verify` 虽然不写 Flash，也会复位或暂停目标。
- **RK 和 HPM 用同次构建的 PDO 契约。** 从 `build/<preset>/firmware/profile-contract/protocol/ethercat/` 取生成物；在 PREOP 核对 Profile 和双向 PDO 映射，不匹配就不进 OP。
- **台架收发改动编译后在台架验收。** 先用生产 `DriverModule` 发一拍全零 MIT，不把它当停机手段。第 N 帧发命令，第 N+1 帧必须读到每个目标轴的本拍新反馈，并核对每轴 CAN 发送完成计数；`WKC=3`、发出 CAN 帧或收到旧反馈，都不算通过。单拍失败不自动重试或转长测。

- **审查 `firmware/` 只列 `hpm-release` 生产可达项，按 [MCU 固件审查规则](docs/当前说明/MCU固件审查规则.md)执行。** 区分源码可证的问题和必须上板测量的时序、资源余量；工具未覆盖不算通过。

细节见[环境准备](docs/当前说明/环境依赖与外部资源准备.md)、[编译调试下载](docs/当前说明/编译调试下载经验总结.md)和[周期契约](docs/当前说明/周期锁存与反馈发布契约.md)。
