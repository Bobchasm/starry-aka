#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
use ax_kspin::SpinNoIrq;
#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
use ax_memory_addr::{PhysAddr, pa};
use ax_plat::console::ConsoleIf;
#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
use ax_plat::console::ConsoleIrqEvent;
#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
use dw_apb_uart::DW8250;
#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
use heapless::Deque;
#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
use spin::Once;

// RK3588 UART2 is the Orange Pi 5 Plus Type-C debug console. U-Boot configures
// its baud rate before entering Starry, so this code only enables RX interrupts;
// it deliberately does not reinitialize the UART or change its baud rate.
#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
const CONSOLE_UART_PADDR: PhysAddr = pa!(0xfeb5_0000);
#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
const CONSOLE_UART_IRQ: usize = 365;
#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
const CONSOLE_UART_MMIO_SIZE: usize = 0x1000;
#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
const CONSOLE_RX_BUF_SIZE: usize = 4096;

#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
struct ConsoleRx {
    uart: DW8250,
    bytes: Deque<u8, CONSOLE_RX_BUF_SIZE>,
}

#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
impl ConsoleRx {
    fn drain_fifo(&mut self) -> ConsoleIrqEvent {
        // Reading LSR also acknowledges the line-status error condition. Save
        // it before draining the FIFO so the TTY layer can observe the error.
        let line_status = self.uart.line_status();
        let mut events = ConsoleIrqEvent::empty();
        if line_status & (1 << 1) != 0 {
            events |= ConsoleIrqEvent::OVERRUN;
        }
        if line_status & ((1 << 2) | (1 << 3) | (1 << 4) | (1 << 7)) != 0 {
            events |= ConsoleIrqEvent::RX_ERROR;
        }

        // Always empty the hardware FIFO, even if the software queue is full.
        // Otherwise the level-triggered UART IRQ would remain asserted and
        // repeatedly enter the handler without making forward progress.
        while let Some(byte) = self.uart.getchar() {
            events |= ConsoleIrqEvent::RX_READY;
            if self.bytes.push_back(byte).is_err() {
                events |= ConsoleIrqEvent::OVERRUN;
            }
        }
        events
    }

    fn read(&mut self, out: &mut [u8]) -> usize {
        let mut count = 0;
        while count < out.len() {
            let Some(byte) = self.bytes.pop_front() else {
                break;
            };
            out[count] = byte;
            count += 1;
        }
        count
    }
}

#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
static CONSOLE_RX: Once<Option<SpinNoIrq<ConsoleRx>>> = Once::new();

#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
fn init_console_rx() -> Option<&'static SpinNoIrq<ConsoleRx>> {
    CONSOLE_RX
        .call_once(|| {
            let vaddr = match axklib::mem::iomap(CONSOLE_UART_PADDR, CONSOLE_UART_MMIO_SIZE) {
                Ok(vaddr) => vaddr.as_usize(),
                Err(err) => {
                    warn!("failed to map RK3588 console UART for interrupt-driven input: {err:?}");
                    return None;
                }
            };
            Some(SpinNoIrq::new(ConsoleRx {
                uart: DW8250::new(vaddr),
                bytes: Deque::new(),
            }))
        })
        .as_ref()
}

#[cfg(all(feature = "irq", feature = "rockchip-soc"))]
fn initialized_console_rx() -> Option<&'static SpinNoIrq<ConsoleRx>> {
    CONSOLE_RX.get()?.as_ref()
}

struct ConsoleIfImpl;

#[impl_plat_interface]
impl ConsoleIf for ConsoleIfImpl {
    /// Writes given bytes to the console.
    fn write_bytes(bytes: &[u8]) {
        let mut remaining = bytes;
        while !remaining.is_empty() {
            let written = somehal::console::_write_bytes(remaining);
            if written == 0 {
                core::hint::spin_loop();
                continue;
            }
            remaining = &remaining[written..];
        }
    }

    /// Reads bytes from the console into the given mutable slice.
    ///
    /// Returns the number of bytes read.
    fn read_bytes(bytes: &mut [u8]) -> usize {
        #[cfg(all(feature = "irq", feature = "rockchip-soc"))]
        if let Some(rx) = initialized_console_rx() {
            return rx.lock().read(bytes);
        }

        let mut read_len = 0;
        while read_len < bytes.len() {
            if let Some(c) = somehal::console::read_byte() {
                bytes[read_len] = c;
            } else {
                break;
            }
            read_len += 1;
        }
        read_len
    }

    /// Returns the IRQ number for the console input interrupt.
    ///
    /// Returns `None` if input interrupt is not supported.
    #[cfg(feature = "irq")]
    fn irq_num() -> Option<usize> {
        #[cfg(feature = "rockchip-soc")]
        {
            init_console_rx()?;
            Some(CONSOLE_UART_IRQ)
        }
        #[cfg(not(feature = "rockchip-soc"))]
        {
            None
        }
    }

    #[cfg(feature = "irq")]
    fn set_input_irq_enabled(_enabled: bool) {
        #[cfg(feature = "rockchip-soc")]
        if let Some(rx) = initialized_console_rx() {
            rx.lock().uart.set_ier(_enabled);
        }
    }

    #[cfg(feature = "irq")]
    fn handle_irq() -> ax_plat::console::ConsoleIrqEvent {
        #[cfg(feature = "rockchip-soc")]
        if let Some(rx) = initialized_console_rx() {
            return rx.lock().drain_fifo();
        }
        ax_plat::console::ConsoleIrqEvent::empty()
    }
}
