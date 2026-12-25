# Device v2 设备节点契约

资源地址为 `arms/left`、`arms/right`、`arms/pair`、`hands/left`、`hands/right`。使用相同 DDS domain 与 namespace。普通 Topic 为 `topics/<资源>/target/v2` 和 `topics/<资源>/state/v2`，服务为 `<资源>/control/v2` 和独立的 `<资源>/stop/v2`。首次引入的 @final 类型只与同版节点互通，破坏性变更升级模块及路径，旧示例服务不变。仅供可信、隔离的进程，租约用于仲裁，DDS 本身未做身份认证或加密。

1. 客户端先订阅状态，读取 instance、资源及维度。调用 control 的 ACQUIRE，提供实例、非空唯一 owner 和约定时钟上的请求截止时间。返回随机 lease 和 generation。重复申请返回 busy，丢失结果时不得接管旧授权。收到 READY 和有效反馈后才可发送目标。控制线程定期 RENEW，授权 1000 ms，首帧等待最多 800 ms。节点不自动使能机械臂。
2. Target 提供 instance、lease、generation、严格递增非零 seq、[约定时钟](../../config/README.md)纳秒 sampled_ns 和 expires_ns，寿命上限 250 ms。禁止未来、迟到和逆序。左/右臂 7 轴，pair 先左后右 14 轴，q 单位 rad，dq 单位 rad/s。速度掩码 bit0 指首个七轴块、bit1 指第二块。默认左手 16 个 0～255 整数，右手 6 个 0～1000 整数，按 profile、dof、maximum 和 channel_order 读取实际布局，固定容量 32，只有前 dof 项有效。仅使用有效通道。连续目标按最新值处理，过期不续命。
3. 正常结束须先观察 applied 等于本地最后序号，再通过 stop 发送 FINISH 和预期末序号。紧急中止发送 ABORT，无末帧等待。请求成功只表示已受理。核对相同实例和代次下 STOPPED、normal 与 applied，随后 RELEASE。超时或故障停止不算正常完成。未确认停机进入 FAULT 并锁住资源。旧代次不得恢复。
4. 状态保留最新值，valid、源时间和序号决定新鲜度。pair 的 applied 为双侧已提交进度下界，独立订阅 pair/state 可同时查看两侧。设备提交不代表物理到位。测试替身 MockHand 每 10 ms 选取最新有效目标，反馈滞后一周期，禁用真实 CAN。丢失的目标不自动重发。

### 读者、写者和诊断

- 只读服务 `<资源>/inspect/v2` 请求包含完整资源名，返回设备类型、调度周期、可用速度掩码、租约时长、两侧占用者的公开标识以及当前状态快照。它不触发硬件查询，不返回令牌。占用者第一项对应单个资源或成对的左侧，第二项仅用于成对的右侧。空值表示未持有。写者发 ACQUIRE 时回传已读到的 generation。
- 每个 Target 还须回传 READY 中的 session。双臂映射到 SDK 会话，模拟手取当前租约代次。只有应用层租约和底层会话均匹配才允许写入。FINISH 必须在最近目标和授权有效期内受理，最后目标已提交，并且与 accepted 一致。
- 状态中的 accepted_count 为本次会话选取并成功交给后端的命令数，序号允许跳跃。first_applied 是第一块的提交序号，peer_applied 仅用于成对第二块。模拟手的 attempted 和 written_mask 表示最近一次尝试序号和已写入通道集合，部分写入时不能推进整手提交序号。submitted_ns 对机械臂是最新观察周期的输出时间，对模拟手是最近整手写入时间。
- 该协议仍处于本地开发阶段，修改 IDL 后应一起重新生成并重启客户端、节点和观察者。不得混用本次开发中的中间构建。

示例流程见 [设备节点说明](../../nodes/README.md)。整机控制通过 [Coordinator](../robot/README.md) 复用同一套设备仲裁。

### YAML 手节点

[Device v2 IDL](v2/Device.idl) 独立于 v1，所有客户端需重新编译。每台节点只读一个配置。默认配置下，左手 L20 V10 压缩掉原始位置的 11～14 号预留位，按五根部、五侧摆、拇指横摆、五指尖排序。右手按拇指旋转、拇指、食指、中指、无名指、小指排序。配置示例见 [左手](../../config/devices/l20_left.yaml) 和 [右手](../../config/devices/rh56e2_right.yaml)。

- 每只手一个工作线程，独立的控制、读回截止时间，同一总线串行交易。默认 50 Hz 选择新指令，30 Hz 整手读回。超期跳过，禁止补发旧指令。period_us 是控制周期。ticks、missed 统计控制调度。stamp_ns 是最近一次整手读取的起始时间，重复状态不能计成新反馈。空闲期也可读，只有 READY/RUNNING 可控。
- 实机须明确选择只读、食指受限或整手模式。只读拒绝 ACQUIRE。食指模式仅允许食指根部变化，左手发送单个食指帧，右手仅写食指。其他目标保持 READY 时的值。written_mask 只记录收到回复的通道。applied 表示本模式所需帧已全部确认。正常停止确认结束发帧和末帧提交，设备仍可能向末目标运动，不能替代物理急停。
- 通信超时、故障、异常读回或部分写入会停止下发并锁定 FAULT。查明原因后手工重启节点，重新发现实例并申请授权，禁止自动续写。旧模拟程序只允许对模拟手发测试轨迹。
