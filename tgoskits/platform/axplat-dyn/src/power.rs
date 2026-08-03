use ax_plat::power::PowerIf;
use fdt_edit::Fdt;

struct PowerImpl;

#[impl_plat_interface]
impl PowerIf for PowerImpl {
    /// Bootstraps the given CPU core with the given initial stack (in physical
    /// address).
    ///
    /// Where `cpu_id` is the logical CPU ID (0, 1, ..., N-1, N is the number of
    /// CPU cores on the platform).
    #[cfg(feature = "smp")]
    fn cpu_boot(cpu_id: usize, _stack_top_paddr: usize) {
        somehal::power::cpu_on(cpu_id).unwrap();
    }

    fn system_reset() -> ! {
        #[cfg(target_arch = "aarch64")]
        {
            system_reset_aarch64()
        }

        #[cfg(not(target_arch = "aarch64"))]
        {
            somehal::power::shutdown()
        }
    }

    /// Shutdown the whole system.
    fn system_off() -> ! {
        somehal::power::shutdown()
    }

    /// Get the number of CPU cores available on this platform.
    fn cpu_num() -> usize {
        somehal::smp::cpu_meta_list().count()
    }
}

#[cfg(target_arch = "aarch64")]
fn system_reset_aarch64() -> ! {
    use smccc::{Hvc, Smc, psci};

    let method = psci_method_from_live_fdt().unwrap_or(PsciMethod::Smc);
    info!("Rebooting via PSCI ({method})...");

    let result = match method {
        PsciMethod::Hvc => psci::system_reset::<Hvc>(),
        PsciMethod::Smc => psci::system_reset::<Smc>(),
    };
    if let Err(err) = result {
        warn!("PSCI system reset failed: {err:?}");
    }
    loop {
        ax_cpu::asm::halt();
    }
}

#[cfg(target_arch = "aarch64")]
fn psci_method_from_live_fdt() -> Option<PsciMethod> {
    let fdt_ptr = somehal::fdt_addr()?;
    let fdt = unsafe { Fdt::from_ptr(fdt_ptr).ok()? };
    let node = fdt
        .find_compatible(&["arm,psci-1.0", "arm,psci-0.2", "arm,psci"])
        .into_iter()
        .next()?
        .as_node();
    match node.get_property("method")?.as_str()? {
        "hvc" => Some(PsciMethod::Hvc),
        "smc" => Some(PsciMethod::Smc),
        _ => None,
    }
}

#[cfg(target_arch = "aarch64")]
#[derive(Clone, Copy)]
enum PsciMethod {
    Smc,
    Hvc,
}

#[cfg(target_arch = "aarch64")]
impl core::fmt::Display for PsciMethod {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Smc => f.write_str("smc"),
            Self::Hvc => f.write_str("hvc"),
        }
    }
}
