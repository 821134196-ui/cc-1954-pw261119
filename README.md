# 干燥线操作台湿度百分位统计模块 (`hum_pct_top`)

按最近 **4,096 个有效采样** 统计湿度分布的可综合 Verilog-2005 模块。输入 10 位原始读数，
输出升序排列后第 **5** 与第 **95** 百分位（排名定义 `rank = ⌈p·n⌉`，`n` 为本次发布
时窗内的有效读数个数），并经单调分段校准表换算为显示值。两个百分位来自**同一帧号的
冻结窗口**，在一个时钟沿原子提交。

- 时钟 50 MHz；采样率为每 8 拍一条有效采样；采样入口与读总线/反压完全解耦，**不丢采样**。
- 模块片上 RAM 逻辑容量 **7,456 字节 = 7.28 KiB**（上限 9 KiB）。
- 完整窗口最迟在帧尾后 **1,029 拍**发布（预算 1,100 拍；50 MHz 下 20.58 µs < 22 µs）；
  `n=0` 时 **1 拍**发布并置无样本标记。
- 读总线暂停时 `bus_rdata` 逐拍保持；过期快照可被跳过，但漏发布计数 `miss_cnt` 累加。
- 校准为单调分段表、双 bank 原子切换；热更新只影响**下一次发布**的显示换算。
- 全部四个规定边界情形均有逐拍自检查账；另有独立 Python 黄金模型随机对拍。

当前回归结果：`tb_scenarios` / `tb_bus_cal` 均 `errors=0` 并打印 `*_PASS`；
4 个随机种子的 cosim 全部 `COSIM_MATCH`（59/59、59/59、52/52、52/52 行）。

---

## 1. 需求与实现对照

| 任务要求 | 实现位置 | 验证 |
|---|---|---|
| 10 位原始输入，第 5/95 百分位，`⌈pn⌉` 排名 | `rtl/hum_pct_top.v` 排名式 `(5n+99)/100`、`(95n+99)/100`；1024 bin 升序 CDF 单 bin/拍扫描 | `tb/tb_scenarios.v` S1/S2/S3、`tools/ref_model.py` |
| `n=0` 无样本标记 | 空窗走 `S_PUB`，`mail_no=1, mail_has=0`，1 拍提交 | S0（id=1，`nos=1, lat=1`） |
| 两个分位同一帧号冻结窗口 | 帧边界锁存 `frame_id_lat/freeze_n`，扫描期间直方图不可变（增量入 FIFO），邮箱单沿原子加载 | S1–S4 帧 trace；S4 跨发布沿读 |
| 50 MHz、每 8 拍一条 | 入口每拍可收一条脉冲；TB 按精确 8 拍间隔驱动；时序以拍计与频率无关 | S1/S2/S3 `send_uniform(...,8)` |
| RAM ≤ 9 KiB | ring 5120 B + hist 1664 B + deltaFIFO 672 B = **7456 B** | 见 §6 台账 |
| 帧尾后 ≤1100 拍发布 | 满扫描 1024 + 换算 4 + 提交 1 = **1029** 拍（仿真实测） | 每个 `do_frame` 测量 `lat=(tC-tE)/20` 并断言 |
| 读暂停保持当前响应 | 读捕获条件 `bus_re && !bus_pause`；暂停时不写 `bus_rdata/rvalid` | `tb_bus_cal.v` P2：8 拍变址循环逐拍断言保持 |
| 允许跳过过期快照并累加漏发布 | 提交时若 `mail_unread=1` 则 `miss_cnt++`；读 0x02 或写 0x0D bit0 消费 | S1/S3/S4、bus_cal P3 精确计数序列 |
| 采样不能丢 | ring 无条件写；直方图增量在 IDLE 直更新，忙时入 256×21 FIFO，DRAIN 每拍回放 | S3b/S3c 内部直方图/ring/FIFO 层级断言；cosim |
| 单调分段校准表 | `rtl/cal_pl_table.v`，最多 16 段，提交前单调性校验 | bus_cal P5–P8 |
| 热更新只影响下一次发布 | 帧边界锁存 `cal_use_bank <= cal_active`；扫描中提交只切活动 bank | bus_cal P6：扫描 E+401 提交，在途帧 10009、下一帧 15014 |
| 四情形逐拍查账 | 未填满 / 整窗同值 / 入出同桶 / 读取跨发布沿 | `tb_scenarios.v` S0–S4（见 §7） |

## 2. 目录结构

```
rtl/
  hum_pct_top.v      顶层统计模块（ring + hist + delta FIFO + FSM + 邮箱 + 总线）
  cal_pl_table.v     双 bank 单调分段线性校准表（写入/单调性提交/组合几何）
tb/
  tb_scenarios.v    四个规定边界情形的逐拍定向自检（单 DUT）
  tb_bus_cal.v       总线协议/暂停/漏发布 + 校准热更新全序列自检
  tb_cosim.v         命令脚本执行器（配合 ref_model.py 对拍）
tools/
  ref_model.py       独立 Python 黄金模型 + 向量生成(gen) + 日志比对(cmp)
  run_all.sh         一键回归（编译、两个定向 TB、多种子 cosim）
docs/
  design.md          逐拍 FSM 调度与不变量台账
```

## 3. 接口

| 端口 | 方向 | 位宽 | 说明 |
|---|---|---|---|
| `clk` | in | 1 | 时钟，50 MHz；所有逻辑同步于上升沿 |
| `rst` | in | 1 | 同步高有效复位（清零直方图/ring/邮箱/计数器/校准默认表） |
| `samp_valid` | in | 1 | 有效采样脉冲，每拍最多一条；脉冲在上升沿被采样 |
| `samp_data` | in | 10 | 原始读数 0..1023，直接作为直方图 bin 索引 |
| `frame_end` | in | 1 | 帧尾单拍脉冲；与该沿同到的采样计入冻结窗 |
| `frame_id` | in | 32 | 帧号，与 `frame_end` 同拍有效，随快照发布 |
| `bus_addr` | in | 8 | 字节/字地址（按寄存器表） |
| `bus_wdata` | in | 32 | 写数据 |
| `bus_we` | in | 1 | 写选通（单拍） |
| `bus_re` | in | 1 | 读选通（单拍；响应为寄存输出，下一拍有效） |
| `bus_pause` | in | 1 | 读总线暂停：为 1 时忽略读捕获，`bus_rdata` 保持 |
| `bus_rdata` | out | 32 | 寄存读响应 |
| `bus_rvalid` | out | 1 | 读响应有效，恰好一个时钟周期 |
| `res_frame_id` | out | 32 | 已发布帧号（= 邮箱 0x02） |
| `res_n` | out | 16 | 冻结窗有效样本数（0..4096） |
| `res_p5_raw / res_p95_raw` | out | 10 | 第 5/95 百分位原始码 |
| `res_p5_hum / res_p95_hum` | out | 16 | 校准后显示值（0.01 工程单位） |
| `res_no_sample` | out | 1 | 最新发布为 `n=0` 无样本标记 |
| `res_has_sample` | out | 1 | 最新发布含样本 |
| `snap_unread` | out | 1 | 邮箱有未被读取/确认的新快照 |
| `pub_cnt` | out | 32 | 已发布帧数 |
| `miss_cnt` | out | 32 | 因覆盖未读快照而跳过的发布次数 |
| `samp_total_cnt` | out | 32 | 累计接收有效采样数（永不丢） |
| `frame_end_cnt` | out | 32 | 收到的帧尾脉冲数 |
| `live_n` | out | 16 | 当前滑动窗占用（0..4096） |
| `busy` | out | 1 | FSM 非 IDLE（扫描/换算/发布/排空） |
| `pub_done` | out | 1 | 快照提交单拍脉冲（提交沿） |

### 读总线时序

`bus_re` 在上升沿被采样且 `bus_pause=0` 时，该沿把 `rd_mux(addr)` 打入
`bus_rdata` 并置 `bus_rvalid=1`；因此主机在**捕获沿之后的下一个周期**读到数据，
`rvalid` 为单拍脉冲。`bus_pause=1` 时不发生捕获，`bus_rdata` 维持上一次响应，
`bus_rvalid` 不置位。

## 4. 寄存器映射

| 地址 | 读写 | 内容 |
|---|---|---|
| `0x01` | R | 状态：`[7] fifo_ovf` `[6] cal_mono_err`（粘滞）`[5] cal_valid` `[4] cal_active`（当前活动 bank）`[3] mail_no` `[2] mail_unread` `[1] busy` `[0] mail_has` |
| `0x02` | R | 已发布帧号；**读此寄存器即消费邮箱**（清 `mail_unread`）。暂停时该读被忽略，不消费 |
| `0x03` | R | 冻结窗 `n` |
| `0x04` | R | 百分位原始打包：`{6'b0, p95[9:0], 6'b0, p5[9:0]}`，如 p95=770/p5=110 → `0x0302_006E` |
| `0x05` | R | 校准值打包：`{p95_hum[15:0], p5_hum[15:0]}` |
| `0x06` | R | `miss_cnt`（漏发布/覆盖计数） |
| `0x07` | R | `pub_cnt` |
| `0x08` | R | `samp_total_cnt` |
| `0x09` | R | `live_n` |
| `0x0A` | R | `frame_end_cnt` |
| `0x0B` | R | 校准表版本号，每次接受提交 +1 |
| `0x0C` | W | 校准提交：**对 0x0C 的一次写就是提交选通**；`wdata[4:0]` = 候选表有效断点个数 `n`（1..16）。提交前做单调性校验 |
| `0x0D` | W | `wdata[0]=1`：显式 ACK/消费邮箱（等价读 0x02） |
| `0x0E` | R/W | 读：`[0] fifo_ovf`；写任意（实现为写 0x0E）清 `fifo_ovf` |
| `0x10..0x1F` | W | 校准断点 `idx=addr[3:0]`：`wdata[9:0]=x`（严格递增码），`wdata[31:16]=y`（16 位非递减工程值）。写入总是落在**非活动 bank** |
| `0x10..0x1F` | R | 读回**活动 bank** 的断点：`{cal_rd_y[15:0], 6'b0, cal_rd_x[9:0]}` |

### 校准热更新序列（主机视角）

```text
; 1) 向非活动 bank 写断点（例如两点表 0..20000，单位 0.01 %RH）
WR 0x10, 0x00000000        ; idx0: x=0    y=0
WR 0x11, 0x4E2003FF        ; idx1: x=1023 y=20000 (0x4E20)
; 2) 提交 n=2；硬件校验 x 严格递增、y 非递减，通过后原子切 bank、version++
WR 0x0C, 0x00000002
; 3) 失败（如 y 下降）则 mono_err=1，活动表与版本均不变
```

默认表两个 bank 均为 `(x=0,y=0)` 与 `(x=1023,y=10000)`，即原始码 0..1023 线性映射
0.00..100.00 %RH（`y = floor(10000·x/1023)`）。

**下一次发布语义**：顶层在帧边界把 `cal_use_bank <= cal_active` 锁存；换算发生在扫描
结束后的 `S_CONV`，全程使用该锁存 bank。因此扫描途中提交新表只改变活动指针，在途帧
仍按旧表换算，下一帧边界才使用新表——不存在同一帧两个分位使用不同校准表的撕裂。

## 5. 架构与数据流

```
 samp ──► ring_mem[4096×10]  (环形，ring_ptr 12 位回绕；满时槽内即最旧样本)
   │            │ 每样本：无条件写新码；满窗时取出旧码
   │            ▼
   │      直方图 delta（新桶 +1 / 旧桶 -1；同桶净零）
   │            ├── state==S_IDLE ──► hist_mem[1024×13] 直接更新
   │            └── 帧处理忙(S_SCAN/S_CONV/S_PUB) ──► fifo_mem[256×21]
   │                                                  记录 {has_out,in,out}
   │                                                  S_DRAIN 每拍回放一条
   ▼
 frame_end ──► S_IDLE 冻结：frame_id_lat / freeze_n=n_start / cal_use_bank
                排名 k5=(5n+99)/100, k95=(95n+99)/100
                S_SCAN：scan_addr 0→1023 每拍一桶，acc 为 CDF，
                        首次 acc+hist[b]≥k 的桶即该排名值
                S_CONV：两点各 2 拍锁存几何 + 精确 floor 插值
                        y = y0 + floor((y1-y0)·(x-x0)/(x1-x0))
                S_PUB ：所有邮箱寄存器在同一时钟沿更新（原子快照）
                        若 mail_unread → miss_cnt++；pub_cnt++；pub_done 脉冲
                S_DRAIN：回放 FIFO 至空且当拍无推入，回 S_IDLE
 bus ──► rd_mux / 校准 bank / 计数器；pause 门控读捕获
```

关键不变量：

1. **采样不丢**：ring 写入和 `samp_total_cnt` 对每个 `samp_valid` 无条件执行，
   与 FSM/总线状态无关；直方图的每个滑动 delta 要么当拍直写，要么入 FIFO 并在
   DRAIN 回放，回放字段方向与直写路径严格等价。
2. **扫描不可变**：`S_SCAN` 期间所有采样 delta 只进 FIFO，`hist_mem` 不被修改，
   所以 CDF 对应帧边界那一瞬间的冻结窗。
3. **原子发布**：帧号、`n`、两个原始分位、两个校准值、标记在同一个 `S_PUB` 沿写入
   邮箱；外部直连端口与总线 0x02..0x05 看到的永远是完整的一代快照。
4. **跨发布沿读的 NBA 语义**：读捕获与提交若在同一上升沿，读侧采样到的是提交前的
   旧邮箱（非阻塞赋值语义），测试 S4 精确对齐该情形。
5. **漏发布记账**：只有“新提交发现旧邮箱未消费”才 `miss_cnt++`；消费路径
   （读 0x02 / 写 0x0D）在非 `S_PUB` 状态生效，提交同沿优先保证新快照为 unread。

FIFO 深度依据：最坏情况下扫描 1024 拍 + 换算/发布 5 拍，按 8 拍一条的系统速率最多
约 130 条延迟 delta；256 深留一倍以上余量；`f_count>=256` 时置 `fifo_ovf` 粘滞位
（0x01[7]/0x0E），此时采样仍写入 ring、不丢失，仅直方图 delta 标记溢出。

## 6. 时序与 RAM 台账

### 6.1 发布延迟（仿真以 `$time` 实测，时钟半周期 10 ns）

| 情形 | 帧尾采样沿 E → 提交沿 | 拍数 | 50 MHz 时间 | 预算 |
|---|---|---|---|---|
| `n=0` | E+1 | **1** | 0.02 µs | ≤1100 |
| `n>0`（含完整 1024 bin 扫描） | 1024 扫描 + 4 换算 + 1 提交 | **1029** | 20.58 µs | ≤1100（22.0 µs，余 71 拍） |

`tb_scenarios` 对每帧用 `lat_out=(tC-tE)/20` 断言 `lat==1` 或 `==1029`。

### 6.2 片上 RAM（逻辑存储，按位宽折算字节）

| 存储器 | 深度 × 位宽 | 比特 | 字节 | 推断用途 |
|---|---|---|---|---|
| `ring_mem` | 4096 × 10 | 40,960 | 5,120 | 滑动窗环形缓冲 |
| `hist_mem` | 1024 × 13（计数最大 4096） | 13,312 | 1,664 | 1024 桶直方图 |
| `fifo_mem` | 256 × 21（`{has_out,in,out}`） | 5,376 | 672 | 扫描期延迟 delta |
| **合计** | | **59,648** | **7,456（7.28 KiB）** | **< 9 KiB（9,216 B）** |

校准双 bank 为 `2 × 16 × (10+16) = 832` 个触发器（约 104 B 等效），不属于片上 RAM；
即便计入也仅 7,560 B。主要运算资源为校准插值的 26 位无符号除法（`S_CONV` 每点一次，
结果在当拍末寄存）；若目标工艺无单周期除法器，可将其替换为多拍迭代除法，帧周期
（≥ 4096×8 = 32,768 拍）内余量充足。

## 7. 四个规定逐拍查账场景（`tb/tb_scenarios.v`）

| 场景 | 构造 | 逐拍/层级断言（全部通过） |
|---|---|---|
| **窗未填满** S1 | 复位后仅 7 个样本 110..770，精确 8 拍间隔，帧 id=2 | `lat=1029`；`n=7`；`k5=1→p5=110`、`k95=7→p95=770`；默认表 `p5h=1075`（⌊10000·110/1023⌋）、`p95h=7526`；总线 0x04=`0x0302006E`；读 0x02 返回 2 并清 unread；S0 未消费被覆盖 → `miss=1` |
| **整窗同值** S2 | 4096 × 1023（gap=8），帧 id=3 | `n=4096`，`k5=205,k95=3892`，两者均落在 bin 1023；`p5h=p95h=10000`；层级 `dut.hist_mem[1023]==4096`、`dut.win_n==4096`、FSM 回 IDLE；消费过 F2 故 `miss` 不增 |
| **入窗与出窗同一桶** S3b/c | 先建窗 `[500, 700×4095]`（F4：700/700，`hist[500]=1,hist[700]=4095`）；再发 500——最旧槽 `ring_mem[7]` 恰为 500（同桶交换，净零）；随后发 800（出 700 入 800，对照） | S3b：`hist[500]` 仍为 1、`hist[700]` 仍 4095、`f_count==0`、`fifo_ovf==0`、`ring_mem[7]==500`，F5 结果仍 700/700；S3c：`hist[700]=4094,hist[800]=1,hist[500]=1`，F6 仍 700/700 |
| **读取正好跨发布时钟** S4 | 消费 F6；建 FA=4096×100（F7）、FB=4096×900（F8）；把 0x04 读捕获沿对齐到 F8 提交沿 `tC8=tE8+1029·20`（在 `tC8-10` 的负沿驱动 `re`） | 跨沿读返回**旧代** `0x0064_0064`（FA=100）；F8 覆盖未读 FA → `mcnt=mcb+1`；新快照 unread=1；撤 strobe 后正常读 0x04 返回新代 `0x0384_0384`（FB=900）；读 0x02 返回 8 并消费 |

`tb_bus_cal.v` 另外覆盖：寄存器映射与 `rvalid` 单拍脉冲（P1）；暂停 8 拍变址循环
逐拍 `rdata==HOLD && rvalid==0`、保持值跨越整帧发布、暂停读 0x02 不消费（P2）；
空帧 F0 消费后 B/C/D 的 `miss` 精确序列 0/1/2 与恢复读 D=`0x0190_0064`、
`pub=4/samp=4/frame_end=4/live=4`（P3）；默认表 512→5004（P4）；两点热更新
版本/状态/回读（P5）；**扫描 E+401 中途提交 T3**：在途 F201=10009（旧 bank T2）、
下一帧 F202=15014（新 bank T3）（P6）；非单调提交拒绝且 `mono_err=1`、版本/活动
bank 不变、换算仍为 15014（P7）；三点 PL `(0,0),(512,1000),(1023,10000)` 下
x=256→500、x=768→5508（P8）。

## 8. 构建与验证

### 一键回归

```bash
./tools/run_all.sh                 # 默认 BUILD_DIR=/tmp/hum_build/regress, SEEDS="1 2 3 4"
# 可选：BUILD_DIR=/tmp/reg SEEDS="1 2 3 7" ./tools/run_all.sh
```

脚本自动：定位 Icarus（优先 `/tmp/tools-deb/root` 的根目录本地前缀，否则用 PATH 中的
`iverilog/vvp`）；编译并运行两个定向 TB（以 `TB_SCEN_PASS`/`TB_BUS_CAL_PASS` 且
日志含 `errors=0` 判定）；编译 `tb_cosim`；对每个种子用 `python3 -I tools/ref_model.py gen`
生成命令脚本与期望日志，`vvp` 回放后用 `ref_model.py cmp` 逐行比对。全部通过打印
`REGRESSION_PASS`，任一失败退出码非 0。日志在 `$BUILD_DIR/logs/`，向量在
`$BUILD_DIR/cosim/`。

### 手动命令（Icarus Verilog 11，Verilog-2005）

```bash
export PATH=/tmp/tools-deb/root/usr/bin:$PATH
export LD_LIBRARY_PATH=/tmp/tools-deb/root/usr/lib/x86_64-linux-gnu:/tmp/tools-deb/root/usr/lib:$LD_LIBRARY_PATH

iverilog -g2005 -o /tmp/tb_scen  rtl/cal_pl_table.v rtl/hum_pct_top.v tb/tb_scenarios.v
vvp /tmp/tb_scen

iverilog -g2005 -o /tmp/tb_buscal rtl/cal_pl_table.v rtl/hum_pct_top.v tb/tb_bus_cal.v
vvp /tmp/tb_buscal

python3 -I tools/ref_model.py gen --seed 1 \
  --cmd /tmp/vec.cmd --exp /tmp/exp.log
iverilog -g2005 -o /tmp/tb_cosim rtl/cal_pl_table.v rtl/hum_pct_top.v tb/tb_cosim.v
vvp /tmp/tb_cosim +CMD=/tmp/vec.cmd +OUT=/tmp/act.log
python3 -I tools/ref_model.py cmp --exp /tmp/exp.log --act /tmp/act.log
```

无根权限环境可把 Debian 的 `iverilog_11.0-1.1+b1_amd64.deb` 用 `dpkg-deb -x`
解到独立目录，并把 `usr/lib/x86_64-linux-gnu` 软链为前缀下的 `usr/x86_64-linux-gnu`
（驱动按相对前缀查找 `ivlpp`），再按上面的 `PATH/LD_LIBRARY_PATH` 使用。

### 验证资产

- **定向自检**：`tb_scenarios.v`（290 行）、`tb_bus_cal.v`（444 行），共数十条
  带时间戳的 `chk` 断言与层级探针（`dut.hist_mem`、`dut.ring_mem`、`dut.f_count`、
  `dut.state`、`dut.cal_version` 等）。
- **独立黄金模型**：`tools/ref_model.py`（纯标准库）以 `deque`+直方图独立实现滑动
  窗口、ceil 排名、同款 floor 分段插值、双 bank 提交校验与邮箱/miss 记账；生成的
  脚本含固定边界序列 + 每种子 2..4 个随机长度/随机码窗口 + 一个 4096 随机全窗 +
  校准序列。已对种子 1–4 全部逐行一致（含 15 个 PUB 与 44 条 RD 行/种子量级）。
- 编译仅有 `cal_pl_table.v` 中 `always @*` 对数组敏感的良性 Icarus 提示，无错误、
  无 RTL 警告。

### 调试中被测试捕获并修复的两个真实缺陷

1. **延迟 FIFO 回放字段错位/方向反**：记录布局为 `{has_out, in_code[19:10],
   out_code[9:0]}`，原 worker 对纯填充记录错误地累加 `out=0` 字段（样本 110 被
   记入 bin 0），且 has_out 分支把新/旧桶加减颠倒；连锁导致后续满窗淘汰时
   `hist[110]` 下溢为 8191，污染所有后续扫描。修复后 S1 即得 110/770，全部级联
   失败消失。
2. **0x0C 提交编码位重叠**：原译码要求 `wdata[0]=1` 为使能、同时 `commit_n=
   wdata[4:0]`，导致 `n=2`（数据 `0x2`，bit0=0）的提交永远不生效，只有奇数 n
   能提交。改为“对 0x0C 的写即提交选通，`n=wdata[4:0]`”，与寄存器文档和
   `tb_bus_cal` 的 P5–P8 序列一致。

## 9. 综合与部署说明

- RTL 仅使用 Verilog-2005 语法（无 SystemVerilog 依赖），存储器为同步写、异步读
  的标准数组推断模式；`cal_pl_table` 的表为可综合寄存器数组。
- 主机侧建议帧周期 ≥ 模块服务时间（最坏 1029 拍 ≈ 20.6 µs）；目标业务中 4096 样本
  ×8 拍 = 32,768 拍（50 MHz 下 655 µs）的帧间隔远大于此。若 `frame_end` 在忙时
  到来，模块锁存一个 `frame_pend/pend_id`，排空后服务该挂起帧（安全网；目标速率下
  不会触发）。
- 总线为同步单周期读/写；`bus_pause` 仅作用于读通道，不影响采样、帧处理与发布。
- 本仓库当前在分支 `pointwise-delivery`；RTL/TB/tools 为新增交付物，未自动提交。
