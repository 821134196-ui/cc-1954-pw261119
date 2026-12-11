# 设计与逐拍查账台账 (`hum_pct_top`)

本文档记录实现的周期级调度、存储台账与四类边界情形的查账锚点，与根目录
`README.md` 配套。所有时间单位为时钟拍（50 MHz 时 1 拍 = 20 ns）。

## 1. 周期级 FSM 调度

复位释放后 `state=S_IDLE`。设 `frame_end` 在上升沿 **E** 被采样（TB 在 E 前一个
负沿驱动 `frame_end`，E 当拍 DUT 采样）。

### 1.1 `n>0` 路径（最坏 1029 拍到提交）

| 边沿 | 当前状态 | 动作 | 下一状态 |
|---|---|---|---|
| E | S_IDLE | 锁存 `frame_id_lat←frame_id`、`cal_use_bank←cal_active`、`freeze_n←n_start`；计算 `k5,k95`；`acc←0, scan_addr←0` | S_SCAN |
| E+1 | S_SCAN | 处理 bin 0：CDF  Crossing 锁存 `p5_raw/p95_raw`；`acc+=hist[0]`；`scan_addr←1` | S_SCAN |
| E+j (1≤j≤1024) | S_SCAN | 处理 bin `j-1`；E+1024 处理 bin 1023（`LAST_BIN`） | E+1024 后 → S_CONV |
| E+1025 | S_CONV(phase0, point=p5) | 锁存校准几何 `cv_y0/y1/dy/dx/sx/loc` | S_CONV phase1 |
| E+1026 | S_CONV(phase1) | 算 `cv_prod=dy·dx`、`cv_term=prod/sx`、得 `cv_out`；写 `res_p5h`；切到 p95、回 phase0 | S_CONV |
| E+1027 | S_CONV(phase0, point=p95) | 锁存 p95 几何 | S_CONV phase1 |
| E+1028 | S_CONV(phase1) | 写 `res_p95h`；`cv_phase←2` | S_PUB |
| **E+1029** | **S_PUB** | 邮箱全部寄存器同沿加载；`mail_no/has`；`mail_unread` 旧值为 1 则 `miss_cnt++`；`pub_cnt++`；`pub_done←1` | S_DRAIN |
| E+1030… | S_DRAIN | 每拍回放一条 FIFO delta；`f_count` 为 0 且当拍无推入时 → S_IDLE | S_IDLE |

实测 `lat=(t(pub_done上升)-t(E))/20 = 1029`（`tb_scenarios` 每帧断言）。

### 1.2 `n=0` 路径

E 当拍 `n_start=0` → 直接 `state←S_PUB`（并清 raw/hum）；E+1 执行提交，
`mail_no=1, mail_has=0`，`pub_done` 脉冲。实测 `lat=1`。

### 1.3 同沿采样与帧尾

`n_start` 是阻塞临时量：
```verilog
n_start = (win_n == WIN) ? 4096 : (win_n + (samp_valid ? 1 : 0));
```
E 当拍若 `samp_valid=1`，入口块先完成 ring 写与直方图 delta（`state` 旧值为
S_IDLE 时直写），帧分支用包含该样本的 `n_start` 冻结——边界样本不丢且计入本帧。

## 2. 滑动窗与直方图的等价维护

- `ring_mem` 深度 4096、宽 10；`ring_ptr` 为 12 位，写到 4095 后 `+1` 自然回 0。
  未满时只写不淘汰，`win_n++`；满时 `ring_ptr` 指向最旧槽，先取
  `old = ring_mem[ring_ptr]` 再用新码覆盖并推进指针。
- 直方图计数宽 13 位（`CNTW=13`，最大 4096）。增量一律用宽度匹配的
  `CNT_ONE = 13'd1`，避免 `{13{1'b1}}` 的全 1 误增。
- 直写路径（S_IDLE）：满窗且 `old != new` 时 `hist[old]-1; hist[new]+1`；
  未满时 `hist[new]+1`；`old==new` 净零，不产生记录。
- 延迟路径（非 IDLE）：记录打包 `FDW=21`：
  - 满窗异桶：`{1'b1, new[9:0], old[9:0]}`；
  - 填充：`{1'b0, new[9:0], 10'b0}`。
  S_DRAIN worker 与直写路径逐字段等价（修复后的正确方向）：
  - `has_out=1`：`hist[out 字段 [9:0]] -= 1`，`hist[in 字段 [19:10]] += 1`；
  - `has_out=0`：`hist[in 字段 [19:10]] += 1`。
- FIFO 占用 `f_count` 在唯一位置更新 `f_count <= f_count + f_push_e - f_pop_e`；
  推入条件含 `f_count < FDEPTH(256)`，否则置 `ovf_set_e` → 粘滞 `fifo_ovf`。
  扫描期按 1/8 速率最多约 130 条，深度 256 不会满。

## 3. 排名与 CDF

整数 ceil 排名（无浮点）：

```text
k5  = (5*n  + 99) / 100
k95 = (95*n + 99) / 100
```

等价于 `ceil(0.05n)`、`ceil(0.95n)`。边界核验：

| n | k5 | k95 | 期望 |
|---|---|---|---|
| 0 | — | — | 无标记 |
| 1 | 1 | 1 | 两个分位同为唯一值 |
| 2 | 1 | 2 | min / max（bus_cal B: 100/200） |
| 3 | 1 | 3 | min / max（C: 100/300） |
| 4 | 1 | 4 | min / max（D: 100/400） |
| 7 | 1 | 7 | 110 / 770（S1） |
| 4096 | 205 | 3892 | 全同值时都落在该桶 |

扫描 Crossing 条件 `(acc < k) && (acc + hist[b] >= k)` 保证每个排名只在首次
达到的桶锁存一次；`acc` 宽 14 位，任意合法直方图总和 ≤ 4096（含仿真中不应出现
的幻影计数除外）。

## 4. 校准换算与热更新

- 几何由 `cal_pl_table` 的组合 `always @*` 对 `use_bank` 指定的 bank 求出
  `(y0,y1,x0,x1,dy,dx,sx,loc)`；`loc=0` 钳低端、`1` 钳高端、`2` 段内插值。
- 顶层 S_CONV 用两拍把几何打进寄存器，再做
  `cv_prod = cv_dy*cv_dx`（26 位）、`cv_term = cv_prod / {16'd0,cv_sx}`，
  段内输出 `cv_y0 + cv_term[15:0]`，与 Python `//` 的 floor 完全一致。
- 提交校验函数对候选 bank 前 `n` 项要求 `x[i] < x[i+1]` 且 `y[i] <= y[i+1]`；
  通过才 `tn[bank]<=n; active_bank<=1-bank; version++`，否则 `mono_err<=1`。
- 热更新隔离靠两级：主机只写**非活动** bank；顶层在帧边界把 `cal_active`
  锁进 `cal_use_bank`。P6 在 F201 扫描中途（E+401）提交 T3，实测
  F201=`10009`（T2：`floor(20000·512/1023)`），F202=`15014`（T3：
  `floor(30000·512/1023)`）。
- 三点表核验：`(0,0),(512,1000),(1023,10000)`：
  x=256 → `floor(1000·256/512)=500`；
  x=768 → `1000 + floor(9000·256/511) = 1000+4508 = 5508`。

## 5. 邮箱、暂停与漏发布记账

- 邮箱寄存器：`mail_frame/mail_n/mail_p5/mail_p95/mail_p5h/mail_p95h/mail_has/
  mail_no/mail_unread`，仅在 S_PUB 一个沿整体更新；直连输出与总线 mux 同源。
- 读捕获：`if (bus_re && !bus_pause) begin bus_rdata<=rd_mux(addr);
  bus_rvalid<=1; end`；`bus_rvalid` 每拍默认清 0，故为单拍脉冲。暂停期间
  `bus_rdata` 无任何写入路径，保持不变。
- 消费事件：`(bus_re && !bus_pause && addr==0x02)` 或
  `(bus_we && addr==0x0D && wdata[0])`；清 `mail_unread` 的语句带
  `state != S_PUB` 条件——提交同沿时新快照的 unread 优先级最高。
- 漏发布：S_PUB 中 `if (mail_unread) miss_cnt <= miss_cnt+1`，随后
  `mail_unread<=1`。bus_cal P3 的精确序列：F0 空帧消费后
  B(n=2) miss=0/unread=1；C 覆盖 B → miss=1；D 覆盖 C → miss=2；
  恢复后读 0x04 得 D、读 0x02 得 103 并消费。

## 6. 四类规定情形的查账锚点

| 情形 | TB | 关键逐拍/层级锚点 |
|---|---|---|
| 窗未填满 | tb_scenarios S1 | 7 样本精确 8 拍间隔；`lat=1029`；端口与 0x04 打包值；`stot=7,live_n=7`；miss=1（S0 未消费） |
| 整窗同值 | tb_scenarios S2 | 4096×1023；`lat=1029`；双 1023/10000；`dut.hist_mem[1023]===4096`、`win_n===4096`、`state===0` |
| 入出同桶 | tb_scenarios S3b/S3c | 同桶交换前后 `hist[500]=1`、`f_count=0`、`fifo_ovf=0`、`ring_mem[7]=500`；异桶对照 `hist[700]=4094/hist[800]=1/hist[500]=1` |
| 读取跨发布沿 | tb_scenarios S4 | 用 `$time` 计算 `tC8=tE8+1029*20`，在 `tC8-10` 负沿置 `re`；`wait(pdone); wait(rv)` 后断言旧代 `0x0064_0064`、`mcnt=mcb+1`；下一正常读得新代 `0x0384_0384` |

所有断言失败都带仿真时间与消息计数；两个定向 TB 结束时打印 `errors=N` 与
`TB_SCEN_PASS/TB_BUS_CAL_PASS`，`tools/run_all.sh` 以双条件（banner +
`errors=0`）判定。

## 7. 独立对拍覆盖

`tools/ref_model.py` 的 `Golden` 以与 RTL 无关的方式维护 `deque` 环和
`hist[1024]`，实现相同排名/插值/双 bank/邮箱 miss 语义；`gen` 产出的命令脚本同时
驱动 `tb_cosim.v` 并生成期望日志，`cmp` 逐行比对 `PUB` 与 `RD`。种子 1–4 全部
`COSIM_MATCH`。命令序列包含：空帧、n=7 未填满、4096 全同值、同桶/异桶滑动、
每种子 2–4 个随机长度随机码窗、一个 4096 全随机窗，以及完整校准热更新/拒绝/
三点 PL 序列。
