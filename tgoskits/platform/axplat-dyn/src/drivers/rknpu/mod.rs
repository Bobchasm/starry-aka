use alloc::vec::Vec;
use core::ptr::NonNull;

use dma_api::DeviceDma;
use fdt_edit::Fdt;
use rdrive::{PlatformDevice, module_driver, probe::OnProbeError, register::FdtInfo};
use rockchip_npu::{Rknpu, RknpuConfig, RknpuType};
use rockchip_pm::{PowerDomain, RockchipPM};

use crate::drivers::{
    DmaImpl, iomap, rk3588_enable_clock, rk3588_get_clock_rate, rk3588_set_clock_rate,
};

static DMA: DmaImpl = DmaImpl;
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

const NPU_TARGET_RATE_HZ: u64 = 800_000_000;
const RKNPU_BOOTARG_CLOCK_PROFILE: &str = "rknpu.clock_profile";
const RKNPU_BOOTARG_FREQ_MHZ: &str = "rknpu.freq_mhz";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RknpuClockProfile {
    Full,
    NoWatchdog,
    Dts,
    DtsRoot,
    Off,
}

impl RknpuClockProfile {
    fn parse(value: &str) -> Option<Self> {
        match value {
            "full" => Some(Self::Full),
            "no-wdt" | "no_watchdog" => Some(Self::NoWatchdog),
            "dts" => Some(Self::Dts),
            "dts-root" | "dts_root" => Some(Self::DtsRoot),
            "off" | "none" => Some(Self::Off),
            _ => None,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::Full => "full",
            Self::NoWatchdog => "no-wdt",
            Self::Dts => "dts",
            Self::DtsRoot => "dts-root",
            Self::Off => "off",
        }
    }

    fn clocks(self) -> &'static [(u32, &'static str)] {
        match self {
            Self::Full => NPU_CLOCKS_FULL,
            Self::NoWatchdog => NPU_CLOCKS_NO_WATCHDOG,
            Self::Dts => NPU_CLOCKS_DTS,
            Self::DtsRoot => NPU_CLOCKS_DTS_ROOT,
            Self::Off => &[],
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct RknpuClockConfig {
    profile: RknpuClockProfile,
    target_rate_hz: u64,
}

impl RknpuClockConfig {
    fn from_bootargs(bootargs: &str) -> Self {
        let profile = bootarg_value(bootargs, RKNPU_BOOTARG_CLOCK_PROFILE)
            .and_then(RknpuClockProfile::parse)
            .unwrap_or(RknpuClockProfile::Full);
        let target_rate_hz = bootarg_value(bootargs, RKNPU_BOOTARG_FREQ_MHZ)
            .and_then(parse_mhz)
            .unwrap_or(NPU_TARGET_RATE_HZ);

        Self {
            profile,
            target_rate_hz,
        }
    }
}

impl Default for RknpuClockConfig {
    fn default() -> Self {
        Self {
            profile: RknpuClockProfile::Full,
            target_rate_hz: NPU_TARGET_RATE_HZ,
        }
    }
}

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

const NPU_CLOCKS_DTS_ROOT: &[(u32, &str)] = &[
    (CLK_NPU_DSU0, "CLK_NPU_DSU0"),
    (ACLK_NPU0, "ACLK_NPU0"),
    (HCLK_NPU0, "HCLK_NPU0"),
    (ACLK_NPU1, "ACLK_NPU1"),
    (HCLK_NPU1, "HCLK_NPU1"),
    (ACLK_NPU2, "ACLK_NPU2"),
    (HCLK_NPU2, "HCLK_NPU2"),
    (PCLK_NPU_ROOT, "PCLK_NPU_ROOT"),
    (HCLK_NPU_ROOT, "HCLK_NPU_ROOT"),
];

const NPU_CLOCKS_NO_WATCHDOG: &[(u32, &str)] = &[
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
];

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

module_driver!(
    name: "Rockchip NPU",
    level: ProbeLevel::PostKernel,
    priority: ProbePriority::DEFAULT,
    probe_kinds: &[
        ProbeKind::Fdt {
            compatibles: &["rockchip,rk3588-rknpu"],
            on_probe: probe
        }
    ],
);

fn probe(info: FdtInfo<'_>, plat_dev: PlatformDevice) -> Result<(), OnProbeError> {
    let regs = info.node.regs();

    let config = RknpuConfig {
        rknpu_type: RknpuType::Rk3588,
    };

    let mut base_regs = Vec::new();
    let page_size = 0x1000;
    for reg in &regs {
        let start_raw = reg.address as usize;
        let end = start_raw + reg.size.unwrap_or(0x1000) as usize;

        let start = start_raw & !(page_size - 1);
        let offset = start_raw - start;
        let end = (end + page_size - 1) & !(page_size - 1);
        let size = end - start;

        base_regs.push(unsafe { iomap(start.into(), size)?.add(offset) });
    }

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

    let dma = DeviceDma::new(u32::MAX as u64, &DMA);
    let npu = Rknpu::new(&base_regs, config, dma);

    let irq_lines = info
        .interrupts()
        .iter()
        .filter_map(|interrupt| decode_irq_cells(&interrupt.specifier))
        .zip(0..base_regs.len())
        .map(|(irq_num, core_idx)| (irq_num, npu.new_irq_handler(core_idx)))
        .collect();
    crate::rknpu::init_irq_runtime(irq_lines).map_err(|err| {
        OnProbeError::other(alloc::format!("failed to prepare RKNPU IRQs: {err:?}"))
    })?;

    plat_dev.register(npu);
    info!("NPU registered successfully");
    Ok(())
}

fn decode_irq_cells(specifier: &[u32]) -> Option<usize> {
    match specifier {
        [irq] => Some(*irq as usize),
        [kind, irq, ..] => match *kind {
            0 => Some(*irq as usize + 32),
            1 => Some(*irq as usize + 16),
            _ => Some(*irq as usize),
        },
        _ => None,
    }
}

fn enable_pm() {
    let mut pm = rdrive::get_one::<RockchipPM>()
        .expect("RockchipPM not found")
        .lock()
        .expect("RockchipPM lock failed");

    // RK3588 NPU power domain IDs (from rockchip-pm rk3588 variant)
    pm.power_domain_on(PowerDomain(9)).unwrap(); // NPUTOP
    pm.power_domain_on(PowerDomain(8)).unwrap(); // NPU
    pm.power_domain_on(PowerDomain(10)).unwrap(); // NPU1
    pm.power_domain_on(PowerDomain(11)).unwrap(); // NPU2
}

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

fn load_clock_config() -> RknpuClockConfig {
    let Some(fdt_addr) = somehal::fdt_addr().and_then(NonNull::new) else {
        return RknpuClockConfig::default();
    };
    let Ok(fdt) = (unsafe { Fdt::from_ptr(fdt_addr.as_ptr()) }) else {
        return RknpuClockConfig::default();
    };
    let Some(chosen_id) = fdt
        .node(fdt.root_id())
        .and_then(|root| root.get_child("chosen"))
    else {
        return RknpuClockConfig::default();
    };
    let Some(bootargs) = fdt
        .node(chosen_id)
        .and_then(|chosen| chosen.get_property("bootargs"))
        .and_then(|prop| prop.as_str())
    else {
        return RknpuClockConfig::default();
    };

    RknpuClockConfig::from_bootargs(bootargs)
}

fn bootarg_value<'a>(bootargs: &'a str, key: &str) -> Option<&'a str> {
    for arg in bootargs.split_ascii_whitespace() {
        let Some((arg_key, value)) = arg.split_once('=') else {
            continue;
        };
        if arg_key == key {
            return Some(value);
        }
    }
    None
}

fn parse_mhz(value: &str) -> Option<u64> {
    let mhz = value.parse::<u64>().ok()?;
    (mhz > 0).then_some(mhz.saturating_mul(1_000_000))
}
