# NPU 时钟优化详解

本文解释 StarryOS 上 RK3588 NPU 时钟优化的背景、代码实现、配置方式和实测效果。该部分属于系统/驱动层优化，主要修改 Starry 的 RKNPU 驱动初始化流程，不改变 YOLO 模型、状态机逻辑或用户程序控制参数。

## 1. 背景问题

在早期测试中，Linux 和 StarryOS 运行相同用户程序、相同 RKNN 模型时，StarryOS 的推理耗时明显更高：

```text
Linux rknn_run: 约 100 ms
StarryOS rknn_run: 约 1 s 到 2 s 以上
```

这种差距不像单纯的 C++ 用户程序开销，更可能来自系统底层：

- NPU 电源域虽然打开，但 NPU 相关 clock gate 没有完整打开；
- NPU 主频处在保守状态；
- NPU 子核心、总线、timer、GRF、PVTM、CM0 等控制路径 clock 状态与 Linux 不一致；
- RKNN runtime 提交任务后等待 NPU 完成的路径被拉长；
- 部分 power/freq/action ioctl 在 StarryOS 中没有完全等价实现。

因此，本优化的目标是：在 StarryOS 的 RKNPU 驱动初始化阶段主动配置 RK3588 NPU 相关时钟，使 NPU 硬件状态更接近 Linux 驱动初始化后的状态，并提供可切换的 clock profile 方便消融实验。

## 2. 核心代码位置

主要代码在：

```text
tgoskits/platform/axplat-dyn/src/drivers/rknpu/mod.rs
tgoskits/platform/axplat-dyn/src/drivers/soc/rockchip/clk/rk3588.rs
```

其中：

- `drivers/rknpu/mod.rs`：RKNPU 驱动 probe、NPU 电源域、clock profile、bootargs 解析、时钟配置。
- `drivers/soc/rockchip/clk/rk3588.rs`：RK3588 CRU 时钟驱动，对外提供 enable clock、get clock rate、set clock rate 等接口。

## 3. 代码实现

### 3.1 NPU 相关 clock id

RKNPU 驱动中定义了 RK3588 NPU 相关 clock id：

```rust
const ACLK_NPU1: u32 = 290;
const HCLK_NPU1: u32 = 291;
const ACLK_NPU2: u32 = 292;
const HCLK_NPU2: u32 = 293;
const HCLK_NPU_CM0_ROOT: u32 = 294;
const FCLK_NPU_CM0_CORE: u32 = 295;
const CLK_NPU_CM0_RTC: u32 = 296;
const PCLK_NPU_PVTM: u32 = 297;
const PCLK_NPU_GRF: u32 = 298;
const CLK_NPU_PVTM: u32 = 299;
const CLK_CORE_NPU_PVTM: u32 = 300;
const ACLK_NPU0: u32 = 301;
const HCLK_NPU0: u32 = 302;
const HCLK_NPU_ROOT: u32 = 303;
const CLK_NPU_DSU0: u32 = 304;
const PCLK_NPU_ROOT: u32 = 305;
const PCLK_NPU_TIMER: u32 = 306;
const CLK_NPUTIMER_ROOT: u32 = 307;
const CLK_NPUTIMER0: u32 = 308;
const CLK_NPUTIMER1: u32 = 309;
const PCLK_NPU_WDT: u32 = 310;
const TCLK_NPU_WDT: u32 = 311;
```

其中 `CLK_NPU_DSU0` 是本次设置目标频率的主要 clock：

```rust
const NPU_TARGET_RATE_HZ: u64 = 800_000_000;
```

默认目标频率为 800 MHz。

### 3.2 clock profile

代码中定义了多个 clock profile：

```rust
enum RknpuClockProfile {
    Full,
    NoWatchdog,
    Dts,
    DtsRoot,
    Off,
}
```

各 profile 含义如下：

| Profile | 含义 |
| --- | --- |
| `full` | 打开较完整的 NPU 相关 clock gate，包括 watchdog clock |
| `no-wdt` | 与 `full` 接近，但不打开 watchdog clock |
| `dts` | 只打开接近 Linux DTS RKNPU 节点声明的核心 clock |
| `dts-root` | 在 `dts` 基础上额外打开 `HCLK_NPU_ROOT` |
| `off` | 不额外打开 NPU clock gate，用于对照实验 |

解析函数支持以下 bootargs：

```text
rknpu.clock_profile=full
rknpu.clock_profile=no-wdt
rknpu.clock_profile=dts
rknpu.clock_profile=dts-root
rknpu.clock_profile=off
```

如果没有指定 `rknpu.clock_profile`，默认使用 `full`。

### 3.3 不同 profile 打开的 clock

`dts` 是保守配置，只打开核心 NPU clock：

```rust
const NPU_CLOCKS_DTS: &[(u32, &str)] = &[
    (CLK_NPU_DSU0, "CLK_NPU_DSU0"),
    (ACLK_NPU0, "ACLK_NPU0"),
    (HCLK_NPU0, "HCLK_NPU0"),
    (ACLK_NPU1, "ACLK_NPU1"),
    (HCLK_NPU1, "HCLK_NPU1"),
    (ACLK_NPU2, "ACLK_NPU2"),
    (HCLK_NPU2, "HCLK_NPU2"),
    (PCLK_NPU_ROOT, "PCLK_NPU_ROOT"),
];
```

`dts-root` 在此基础上增加 `HCLK_NPU_ROOT`：

```rust
const NPU_CLOCKS_DTS_ROOT: &[(u32, &str)] = &[
    ...
    (HCLK_NPU_ROOT, "HCLK_NPU_ROOT"),
];
```

`full` 打开更完整的 NPU 子系统 clock：

```rust
const NPU_CLOCKS_FULL: &[(u32, &str)] = &[
    (ACLK_NPU1, "ACLK_NPU1"),
    (HCLK_NPU1, "HCLK_NPU1"),
    (ACLK_NPU2, "ACLK_NPU2"),
    (HCLK_NPU2, "HCLK_NPU2"),
    (HCLK_NPU_CM0_ROOT, "HCLK_NPU_CM0_ROOT"),
    (FCLK_NPU_CM0_CORE, "FCLK_NPU_CM0_CORE"),
    (CLK_NPU_CM0_RTC, "CLK_NPU_CM0_RTC"),
    (PCLK_NPU_PVTM, "PCLK_NPU_PVTM"),
    (PCLK_NPU_GRF, "PCLK_NPU_GRF"),
    (CLK_NPU_PVTM, "CLK_NPU_PVTM"),
    (CLK_CORE_NPU_PVTM, "CLK_CORE_NPU_PVTM"),
    (ACLK_NPU0, "ACLK_NPU0"),
    (HCLK_NPU0, "HCLK_NPU0"),
    (HCLK_NPU_ROOT, "HCLK_NPU_ROOT"),
    (CLK_NPU_DSU0, "CLK_NPU_DSU0"),
    (PCLK_NPU_ROOT, "PCLK_NPU_ROOT"),
    (PCLK_NPU_TIMER, "PCLK_NPU_TIMER"),
    (CLK_NPUTIMER_ROOT, "CLK_NPUTIMER_ROOT"),
    (CLK_NPUTIMER0, "CLK_NPUTIMER0"),
    (CLK_NPUTIMER1, "CLK_NPUTIMER1"),
    (PCLK_NPU_WDT, "PCLK_NPU_WDT"),
    (TCLK_NPU_WDT, "TCLK_NPU_WDT"),
];
```

这样设计的目的不是一开始就假定某一组一定最优，而是让测试可以比较：

- 多打开 clock gate 是否更稳定；
- root clock 是否关键；
- watchdog clock 是否会引入副作用；
- 完全不额外开 clock 的对照情况。

### 3.4 从 bootargs 读取配置

代码通过 FDT 的 `/chosen/bootargs` 读取配置：

```rust
fn load_clock_config() -> RknpuClockConfig {
    let Some(fdt_addr) = somehal::fdt_addr().and_then(NonNull::new) else {
        return RknpuClockConfig::default();
    };
    let Ok(fdt) = (unsafe { Fdt::from_ptr(fdt_addr.as_ptr()) }) else {
        return RknpuClockConfig::default();
    };
    ...
    RknpuClockConfig::from_bootargs(bootargs)
}
```

配置结构为：

```rust
struct RknpuClockConfig {
    profile: RknpuClockProfile,
    target_rate_hz: u64,
}
```

支持两个启动参数：

```text
rknpu.clock_profile=<profile>
rknpu.freq_mhz=<freq>
```

例如：

```text
rknpu.clock_profile=full rknpu.freq_mhz=800
rknpu.clock_profile=full rknpu.freq_mhz=600
rknpu.clock_profile=no-wdt rknpu.freq_mhz=800
```

如果没有指定，则默认：

```text
rknpu.clock_profile=full
rknpu.freq_mhz=800
```

### 3.5 probe 阶段执行顺序

RKNPU probe 阶段的关键流程如下：

```rust
enable_pm();

let clock_config = load_clock_config();

info!("NPU power enabled");
enable_clocks(clock_config.profile);

match rk3588_set_clock_rate(CLK_NPU_DSU0, clock_config.target_rate_hz) {
    Ok(rate) => info!(
        "NPU clock profile={} target={} Hz, configured={rate} Hz",
        clock_config.profile.name(),
        clock_config.target_rate_hz
    ),
    Err(err) => warn!("Failed to configure NPU clock: {err}"),
}

match rk3588_get_clock_rate(CLK_NPU_DSU0) {
    Ok(rate) => info!("NPU clock rate={rate} Hz"),
    Err(err) => warn!("Failed to read NPU clock rate: {err}"),
}
```

执行顺序是：

1. 打开 NPU 相关 power domain；
2. 从 bootargs 读取 clock profile 和目标频率；
3. 根据 profile 打开 clock gate；
4. 设置 `CLK_NPU_DSU0` 目标频率；
5. 读回当前 NPU clock rate；
6. 创建并注册 RKNPU 设备。

这个顺序保证了 RKNN runtime 第一次使用 NPU 之前，NPU 电源和时钟已经尽量配置到目标状态。

### 3.6 NPU power domain

RKNPU probe 中先打开 RK3588 NPU 相关 power domain：

```rust
fn enable_pm() {
    let mut pm = rdrive::get_one::<RockchipPM>()
        .expect("RockchipPM not found")
        .lock()
        .expect("RockchipPM lock failed");

    pm.power_domain_on(PowerDomain(9)).unwrap();  // NPUTOP
    pm.power_domain_on(PowerDomain(8)).unwrap();  // NPU
    pm.power_domain_on(PowerDomain(10)).unwrap(); // NPU1
    pm.power_domain_on(PowerDomain(11)).unwrap(); // NPU2
}
```

这说明本优化不是只设置频率，而是把 NPU 电源域和时钟状态一起考虑。

### 3.7 clock gate 启用逻辑

```rust
fn enable_clocks(profile: RknpuClockProfile) {
    let clocks = profile.clocks();
    info!(
        "NPU clock gate profile={} count={}",
        profile.name(),
        clocks.len()
    );
    for (id, name) in clocks {
        if let Err(err) = rk3588_enable_clock(*id) {
            warn!("Failed to enable NPU clock {name}: {err}");
        }
    }
}
```

这里单个 clock enable 失败不会导致 probe 失败，而是记录 warning 后继续。这是为了避免某些 clock 在当前硬件状态下已经打开、不可控或暂时无法配置时，直接导致整个 NPU 驱动注册失败。

真正操作 CRU 的接口在 RK3588 clock 驱动中：

```rust
pub(crate) fn rk3588_enable_clock(id: u32) -> Result<(), OnProbeError>
pub(crate) fn rk3588_get_clock_rate(id: u32) -> Result<u64, OnProbeError>
pub(crate) fn rk3588_set_clock_rate(id: u32, rate: u64) -> Result<u64, OnProbeError>
```

内部调用 `rockchip_soc::Cru`：

```rust
self.inner.clk_enable(id)
self.inner.clk_get_rate(id)
self.inner.clk_set_rate(id, rate)
```

## 4. 使用方式

启动 Starry 时，在 opi 中通过 bootargs 指定 clock profile：

```bash
fdt set /chosen bootargs "root=PARTUUID=1339c21f-27f3-db4d-84f2-ef62b06364b4 rootwait rootfstype=ext4 earlycon=uart8250,mmio32,0xfeb50000 console=ttyS2,1500000 rknpu.clock_profile=full rknpu.freq_mhz=800"
```

常用测试配置：

| 名称 | bootargs |
| --- | --- |
| `full800` | `rknpu.clock_profile=full rknpu.freq_mhz=800` |
| `full600` | `rknpu.clock_profile=full rknpu.freq_mhz=600` |
| `off600` | `rknpu.clock_profile=off rknpu.freq_mhz=600` |
| `dts800` | `rknpu.clock_profile=dts rknpu.freq_mhz=800` |
| `dts-root800` | `rknpu.clock_profile=dts-root rknpu.freq_mhz=800` |
| `no-wdt800` | `rknpu.clock_profile=no-wdt rknpu.freq_mhz=800` |

后续推荐 SOTA 配置：

```text
rknpu.clock_profile=full
rknpu.freq_mhz=800
```

## 5. 实验效果

### 5.1 核心结论

从消融数据看，clock 优化不是本轮性能跃迁的最大单一因素。真正把 StarryOS 从秒级推理降到百毫秒级推理的主要是 RR/aggressive 快路径和 I/O 唤醒相关优化。

但是 clock profile 仍然重要，因为它影响：

- NPU 初始化状态是否完整；
- NPU clock gate 是否开启充分；
- NPU 高频运行是否稳定；
- UVC/RKNN 长时间运行时是否容易出现异常；
- 后续 SOTA 配置是否可复现。

### 5.2 state-machine 测试结果

| 配置 | 成功率 | total mean/p50 ms | rknn mean/p50 ms | 备注 |
| --- | ---: | ---: | ---: | --- |
| `full800 aggressive` | 98% | 484.9/340.0 | 178.8/178.7 | 当前推荐 |
| `full800 rr` | 94% | 348.9/330.0 | 179.0/179.1 | 整环更低，但成功率略低 |
| `full600 aggressive` | 90% | 509.4/330.0 | 178.8/179.0 | 动作阶段波动更大 |
| `nowdt800 aggressive` | 80% | 522.6/340.0 | 178.8/178.8 | 稳定性较差 |
| `dts800 aggressive` | 54% | 596.8/330.0 | 179.0/179.0 | no_ball 较多 |

可以看到，在快路径下，各 clock profile 的 `rknn_run` 基本都在 178-181 ms 左右。差异主要体现在成功率、`total` 波动和稳定性上。

### 5.3 clock observe 消融结果

| 配置 | 成功率 | total mean/p50 ms | rknn mean/p50 ms |
| --- | ---: | ---: | ---: |
| `full600 rr-auto` | 94% | 311.6/263.1 | 178.2/178.6 |
| `full800 rr-auto` | 96% | 358.8/380.6 | 177.6/177.6 |
| `nowdt800 rr-auto` | 92% | 389.6/388.7 | 177.5/177.3 |
| `off600 rr-auto` | 92% | 399.7/408.7 | 177.4/177.1 |

这组数据说明：

- `rknn_run` 对 clock profile 不敏感；
- `total` 的差异更多来自 `capture_wait` 和采样节奏；
- 不能只看一次 observe 的 `total mean` 判断 clock 最优；
- 需要结合状态机成功率和实际运行稳定性选择配置。

### 5.4 为什么不推荐 no-wdt800

`no-wdt800` 的 `rknn_run` 均值不差，但实际测试时出现过：

```text
[UvcCapture] drop invalid MJPEG frame
E RKNN: failed to submit!
[detect] rknn_run -1
```

这说明该配置可能在长时间运行或连续测试后引入 NPU/UVC 链路不稳定。作为实验对照可以保留，但不适合作为最终 SOTA 默认配置。

## 6. 最终结论

NPU 时钟优化的主要贡献不是单独把推理时间从秒级降到百毫秒级，而是补齐 StarryOS 下 RK3588 NPU 子系统初始化状态，使后续 RR/aggressive 和 I/O 唤醒优化可以在更可控的硬件状态上运行。

最终推荐配置：

```text
rknpu.clock_profile=full
rknpu.freq_mhz=800
```

报告中建议这样表述：

> 我们在 StarryOS 的 RKNPU 驱动 probe 阶段补齐了 RK3588 NPU 子系统的 clock gate 和 NPU DSU 频率配置，并通过 bootargs 暴露 `rknpu.clock_profile` 与 `rknpu.freq_mhz` 做消融。该优化的目标是让 StarryOS 下 NPU 初始化状态更接近 Linux 驱动，避免 NPU 在保守或不完整 clock 状态下运行。实测表明，在 RR/aggressive 快路径生效后，不同 clock profile 对 `rknn_run` 均值影响不大，说明时钟不是本轮秒级到百毫秒级跃迁的主因；但 `full800` 在状态机测试中稳定性最好，因此作为后续 SOTA 默认配置。

## 7. 后续可继续优化方向

1. 继续核对 Linux RK3588 RKNPU 驱动中的 power/frequency/QoS 逻辑，确认 StarryOS 是否缺少关键 action ioctl。
2. 打印并记录实际 `CLK_NPU_DSU0` 配置后频率，确认目标频率与硬件实际分频是否一致。
3. 对 `no-wdt800` 的 `RKNN failed to submit` 做长时间复现，判断是否与 watchdog clock、NPU 复位或电源状态有关。
4. 将 clock profile 与温度、供电、电池电量一起记录，避免把硬件供电波动误判为系统优化效果。
5. 继续分析 `inputs_set`，因为当前 StarryOS 与 Linux 的差距中，输入设置阶段仍慢约 5-6 倍。
