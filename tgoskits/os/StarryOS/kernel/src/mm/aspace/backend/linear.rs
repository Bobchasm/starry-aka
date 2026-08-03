use alloc::sync::Arc;
use core::any::Any;

use ax_errno::AxResult;
use ax_hal::paging::{MappingFlags, PageSize, PageTableCursor};
use ax_memory_addr::{PhysAddr, PhysAddrRange, VirtAddr, VirtAddrRange};
use ax_sync::Mutex;

use super::{AddrSpace, Backend, BackendOps};

/// Linear mapping backend.
///
/// The offset between the virtual address and the physical address is
/// constant, which is specified by `pa_va_offset`. For example, the virtual
/// address `vaddr` is mapped to the physical address `vaddr - pa_va_offset`.
#[derive(Clone)]
pub struct LinearBackend {
    start: VirtAddr,
    offset: isize,
    shared: bool,
    _retainer: Option<Arc<dyn Any + Send + Sync>>,
}

impl LinearBackend {
    pub fn with_start(&self, new_start: VirtAddr) -> Self {
        Self {
            start: new_start,
            offset: self.offset + (new_start.as_usize() as isize - self.start.as_usize() as isize),
            shared: self.shared,
            _retainer: self._retainer.clone(),
        }
    }

    fn pa(&self, va: VirtAddr) -> PhysAddr {
        PhysAddr::from((va.as_usize() as isize - self.offset) as usize)
    }

    pub const fn is_shared(&self) -> bool {
        self.shared
    }
}

impl BackendOps for LinearBackend {
    fn page_size(&self) -> PageSize {
        PageSize::Size4K
    }

    fn map(&self, range: VirtAddrRange, flags: MappingFlags, pt: &mut PageTableCursor) -> AxResult {
        let pa_range = PhysAddrRange::from_start_size(self.pa(range.start), range.size());
        debug!("Linear::map: {range:?} -> {pa_range:?} {flags:?}");
        pt.map_region(range.start, |va| self.pa(va), range.size(), flags, false)?;
        Ok(())
    }

    fn unmap(&self, range: VirtAddrRange, pt: &mut PageTableCursor) -> AxResult {
        let pa_range = PhysAddrRange::from_start_size(self.pa(range.start), range.size());
        debug!("Linear::unmap: {range:?} -> {pa_range:?}");
        pt.unmap_region(range.start, range.size())?;
        Ok(())
    }

    fn clone_map(
        &self,
        _range: VirtAddrRange,
        _flags: MappingFlags,
        _old_pt: &mut PageTableCursor,
        _new_pt: &mut PageTableCursor,
        _new_aspace: &Arc<Mutex<AddrSpace>>,
    ) -> AxResult<Backend> {
        Ok(Backend::Linear(self.clone()))
    }

    fn split(&mut self, _align_diff: usize) -> Option<Backend> {
        // linear backend can be trivially split since it does not have any state.
        Some(Backend::Linear(self.clone()))
    }

    fn shrink_left(&mut self, _shrink_size: usize) {
        // linear backend can be trivially shrunk since it does not have any state.
    }

    fn shrink_right(&mut self, _shrink_size: usize) {
        // linear backend can be trivially shrunk since it does not have any state.
    }
}

impl Backend {
    pub fn new_linear(start: VirtAddr, offset: isize, shared: bool) -> Self {
        Self::new_linear_with_retainer(start, offset, shared, None)
    }

    pub fn new_linear_with_retainer(
        start: VirtAddr,
        offset: isize,
        shared: bool,
        retainer: Option<Arc<dyn Any + Send + Sync>>,
    ) -> Self {
        Self::Linear(LinearBackend {
            start,
            offset,
            shared,
            _retainer: retainer,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cloned_linear_backends_retain_device_memory() {
        let owner = Arc::new(());
        let weak = Arc::downgrade(&owner);
        let retainer: Arc<dyn Any + Send + Sync> = owner;
        let Backend::Linear(mut backend) =
            Backend::new_linear_with_retainer(0x1000.into(), 0, true, Some(retainer))
        else {
            unreachable!();
        };

        let split = backend.split(0).expect("linear backend must be splittable");
        drop(backend);
        assert!(weak.upgrade().is_some());
        drop(split);
        assert!(weak.upgrade().is_none());
    }
}
