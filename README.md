# 简易 AXI4 SoC

基于 AXI4 总线的 SoC 框架，用于在 FPGA 上验证 CPU IP。CPU 通过 AXI4 主接口接入，挂载 SRAM 和 UART 外设。

## 地址映射

| 地址范围 | 从设备 | 说明 |
|---|---|---|
| `0x1c000000 ~ 0x1c3FFFFF` | BaseRAM | 片外异步 SRAM，4MB |
| `0x1c400000 ~ 0x1c7FFFFF` | ExtRAM | 片外异步 SRAM，4MB |
| `0xBFD003F8` | UART Data (R/W) | `[7:0]` 收发数据 |
| `0xBFD003FC` | UART Status (R) | `[0]` TX idle, `[1]` RX ready |
| 其他 | Error (SLVERR) | 返回 AXI decode error |

CPU 复位后从 `0x1c000000` 取指。小端序。

## 文件说明

```
sources_1/new/
├── thinpad_top.v        # SoC 顶层
├── axi_sram_bridge.v    # AXI4 → 异步 SRAM 桥
├── axi_uart.v           # AXI4 → UART 桥（115200-8-N-1）
└── async.v              # UART 收发器（支持 FAST_SIM 快速仿真）

sources_1/ip/clk_wiz_0/  # Xilinx Clocking Wizard IP（PLL）

sim_1/new/
├── tb.sv                # 仿真 testbench
└── sram_model.v         # SRAM 仿真模型（AS7C34098A）
```

## 如何接入你的 CPU

**Step 1: 确保 CPU 顶层接口与 AXI4 兼容**

`thinpad_top.v` 中 CPU 实例化的 AXI 信号（`core_top u_cpu`）需要与你的 CPU 顶层匹配。

如果你的 CPU 不使用某些 AXI 侧带信号（`arlock`, `arcache`, `arprot`, `wid` 等），可以用 `0` 或 NC 连接。

**Step 2: 调整参数**

`thinpad_top.v` 顶部有三个关键参数：

```verilog
localparam CPU_CLK_HZ  = 20_000_000;   // 必须与 PLL 输出频率一致
localparam SRAM_ACCESS = 2;            // SRAM 访问周期数
parameter  FAST_SIM    = 0;            // 1=快速仿真（综合时间默认为 0）
```

| 参数 | 说明 |
|---|---|
| `CPU_CLK_HZ` | CPU 时钟频率 (Hz)，影响 UART 波特率计算 |
| `SRAM_ACCESS` | 每个 SRAM beat 的时钟周期数。需满足 `SRAM_ACCESS / f_clk > SRAM 访问时间`。50MHz 建议 2，100MHz 建议 3 |
| `FAST_SIM` | 仿真时由 testbench 设为 1（1 bit/clk），综合时保持 0（真实波特率） |

## 时钟和复位

- **PLL**：`clk_wiz_0`，输入 `clk_50M` (50MHz)，输出 `cpu_clk`
  - Vivado 中双击 IP 可修改输出频率
- **复位**：`cpu_rst_n = pll_locked && !reset_btn`
  - 异步复位，同步释放（2 级同步器）
  - 释放后 CPU 从 `0x1c000000` 开始执行

## UART

- 波特率：115200，8 数据位，1 停止位，无校验
- 接入 CPU 的 AXI 总线后，通过读写 `0xBFD003F8` / `0xBFD003FC` 访问
