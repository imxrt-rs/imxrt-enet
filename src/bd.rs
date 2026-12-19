//! Enhanced buffer descriptors.
//!
//! Buffer descriptors (BD) are defined with register access layer (RAL) compatibility.
//! These definitions come from the i.MX RT 1170 reference manual, revision 2.

#![expect(
    clippy::new_without_default,
    reason = "default() isn't const, useless for static init"
)]

pub(crate) mod rxbd;
pub(crate) mod txbd;

use core::sync::atomic::Ordering;

/// An allocation for transmit and receive descriptors.
#[repr(align(64))]
pub struct DescriptorRing<D, const N: usize>([D; N]);

/// A ring of `N` receive descriptors.
pub type ReceiveDescriptors<const N: usize> = DescriptorRing<rxbd::RxBD, N>;
/// A ring of `N` transmit descriptors.
pub type TransmitDescriptors<const N: usize> = DescriptorRing<txbd::TxBD, N>;

impl<const N: usize> DescriptorRing<rxbd::RxBD, N> {
    /// Allocate a ring of receive descriptors.
    #[must_use]
    pub const fn new() -> Self {
        Self([const { rxbd::RxBD::zero() }; N])
    }
}

impl<const N: usize> DescriptorRing<txbd::TxBD, N> {
    /// Allocate a ring of transmit descriptors.
    #[must_use]
    pub const fn new() -> Self {
        Self([const { txbd::TxBD::zero() }; N])
    }
}

/// An allocation for a single Ethernet frame buffer.
///
/// `MTU` is the maximum transmission unit, or the most
/// number of bytes that this single Ethernet frame could
/// send. Usually, you'll place each `DataBuffer` in an
/// array.
///
/// Internally, the driver may limit the maximum frame
/// length. However, you're still required to maintain
/// alignment and a "multiple of 16 bytes" size.
#[repr(align(64))]
pub struct DataBuffer<const MTU: usize>([u8; MTU]);

impl<const MTU: usize> DataBuffer<MTU> {
    /// Allocate a single Ethernet frame buffer.
    #[must_use]
    pub const fn new() -> Self {
        Self([0_u8; MTU])
    }
}

/// Buffers for Ethernet frames.
///
/// `COUNT` is how many `MTU`-sized buffers are available to
/// receive and transmit. By default, `MTU` is 1536 bytes.
///
/// Each buffer requires its own DMA descriptor. Those are
/// allocated by default when you reference [`ReceiveBuffers`]
/// and [`TransmitBuffers`].
pub struct IoBuffers<D, const COUNT: usize, const MTU: usize> {
    ring: DescriptorRing<D, COUNT>,
    buffers: [DataBuffer<MTU>; COUNT],
}

/// Buffers in the transmit path.
pub type TransmitBuffers<const COUNT: usize, const MTU: usize = 1536> =
    IoBuffers<txbd::TxBD, COUNT, MTU>;
/// Buffers in the receive path.
pub type ReceiveBuffers<const COUNT: usize, const MTU: usize = 1536> =
    IoBuffers<rxbd::RxBD, COUNT, MTU>;

impl<D, const COUNT: usize, const MTU: usize> IoBuffers<D, COUNT, MTU> {
    const fn with_ring(ring: DescriptorRing<D, COUNT>) -> Self {
        assert!(MTU.is_multiple_of(16));
        Self {
            ring,
            buffers: [const { DataBuffer([0; MTU]) }; COUNT],
        }
    }
}

fn init_tx_bds<'a, const MTU: usize>(
    descriptors: &'a mut [txbd::TxBD],
    buffers: &'a mut [DataBuffer<MTU>],
) {
    for (descriptor, buffer) in descriptors.iter_mut().zip(buffers.iter_mut()) {
        descriptor
            .data_buffer_pointer
            .store(buffer.0.as_mut_ptr() as _, Ordering::SeqCst);
    }

    // When the DMA engine reaches this descriptor, it needs to wrap
    // around to the first descriptor.
    if let Some(descriptor) = descriptors.last_mut() {
        descriptor
            .flags
            .fetch_or(txbd::FLAGS_WRAP, Ordering::SeqCst);
    }
}

impl<const COUNT: usize, const MTU: usize> IoBuffers<txbd::TxBD, COUNT, MTU> {
    /// Allocate space for the buffers and their descriptors.
    pub const fn new() -> Self {
        Self::with_ring(DescriptorRing([const { txbd::TxBD::zero() }; COUNT]))
    }

    /// Take the buffers and represent them as slices.
    pub fn take(&'static mut self) -> IoSlices<'static, txbd::TxBD> {
        TransmitSlices::new(&mut self.ring, &mut self.buffers)
    }
}

fn init_rx_bds<'a, const MTU: usize>(
    descriptors: &'a mut [rxbd::RxBD],
    buffers: &'a mut [DataBuffer<MTU>],
) {
    for (descriptor, buffer) in descriptors.iter_mut().zip(buffers.iter_mut()) {
        descriptor
            .data_buffer_pointer
            .store(buffer.0.as_mut_ptr() as _, Ordering::Relaxed);
        // Zero all other flags.
        descriptor.flags.store(rxbd::FLAGS_EMPTY, Ordering::SeqCst);
    }

    // When the DMA engine reaches this descriptor, it needs to wrap
    // around to the first descriptor.
    if let Some(descriptor) = descriptors.last_mut() {
        descriptor
            .flags
            .fetch_or(rxbd::FLAGS_WRAP, Ordering::SeqCst);
    }
}

impl<const COUNT: usize, const MTU: usize> IoBuffers<rxbd::RxBD, COUNT, MTU> {
    /// Allocate space for the buffers and their descriptors.
    pub const fn new() -> Self {
        Self::with_ring(DescriptorRing([const { rxbd::RxBD::zero() }; COUNT]))
    }

    /// Take the buffers and represent them as slices.
    pub fn take(&'static mut self) -> IoSlices<'static, rxbd::RxBD> {
        ReceiveSlices::new(&mut self.ring, &mut self.buffers)
    }
}

/// Tracks buffers and a ring of descriptors.
pub struct IoSlices<'a, D> {
    ring: &'a mut [D],
    mtu: usize,
    index: usize,
}

/// Slice of receive buffers and descriptors.
pub type ReceiveSlices<'a> = IoSlices<'a, rxbd::RxBD>;
/// Slice of transmit buffers and descriptors.
pub type TransmitSlices<'a> = IoSlices<'a, txbd::TxBD>;

impl<'a, D> IoSlices<'a, D> {
    pub(crate) fn as_ptr(&self) -> *const D {
        self.ring.as_ptr()
    }
    pub(crate) fn mtu(&self) -> usize {
        self.mtu
    }
    pub(crate) fn len(&self) -> usize {
        self.ring.len()
    }
}

impl<D> IoSlices<'_, D> {
    fn next_impl<'a, R: 'a>(
        &'a mut self,
        check: impl FnOnce(&D) -> bool,
        ready: R,
    ) -> Option<IoToken<'a, D, R>> {
        let next = (self.index + 1) % self.ring.len();
        let descriptor = self.ring.get_mut(self.index).unwrap();
        if check(descriptor) {
            Some(IoToken {
                descriptor,
                index: &mut self.index,
                next,
                mtu: self.mtu,
                ready,
            })
        } else {
            None
        }
    }
}

pub struct IoToken<'a, D, R> {
    descriptor: &'a mut D,
    index: &'a mut usize,
    next: usize,
    mtu: usize,
    ready: R,
}

pub type TxToken<'a> = IoToken<'a, txbd::TxBD, crate::TxReady<'a>>;
pub type RxToken<'a> = IoToken<'a, rxbd::RxBD, crate::RxReady<'a>>;

impl<'a> ReceiveSlices<'a> {
    /// Pair a descriptor ring with buffers for receiving data.
    #[must_use]
    pub fn new<const N: usize, const MTU: usize>(
        descriptors: &'a mut DescriptorRing<rxbd::RxBD, N>,
        buffers: &'a mut [DataBuffer<MTU>; N],
    ) -> Self {
        const {
            assert!(
                MTU != 0 && MTU.is_multiple_of(16),
                "MTU must be a non-zero multiple of 16"
            )
        };
        init_rx_bds(&mut descriptors.0, buffers);
        Self {
            ring: &mut descriptors.0,
            mtu: MTU,
            index: 0,
        }
    }
}

impl ReceiveSlices<'_> {
    pub(crate) fn next_token<'a>(&'a mut self, ready: crate::RxReady<'a>) -> Option<RxToken<'a>> {
        self.next_impl(|rxbd| !rxbd.is_empty(), ready)
    }

    // Mark all descriptors empty, and reset software's ring pointer.
    pub(crate) fn reset(&mut self) {
        for descriptor in self.ring.iter() {
            let wrap = descriptor.flags.load(Ordering::SeqCst) & rxbd::FLAGS_WRAP;
            descriptor
                .flags
                .store(rxbd::FLAGS_EMPTY | wrap, Ordering::SeqCst);
        }
        self.index = 0;
    }
}

impl<'a> TransmitSlices<'a> {
    /// Pair a descriptor ring with buffers for transmitting data.
    #[must_use]
    pub fn new<const N: usize, const MTU: usize>(
        descriptors: &'a mut DescriptorRing<txbd::TxBD, N>,
        buffers: &'a mut [DataBuffer<MTU>; N],
    ) -> Self {
        init_tx_bds(&mut descriptors.0, buffers);
        Self {
            ring: &mut descriptors.0,
            mtu: MTU,
            index: 0,
        }
    }
}

impl TransmitSlices<'_> {
    pub(crate) fn next_token<'a>(&'a mut self, ready: crate::TxReady<'a>) -> Option<TxToken<'a>> {
        self.next_impl(|txbd| !txbd.is_ready(), ready)
    }

    // Mark all descriptors empty, and reset software's ring pointer.
    pub(crate) fn reset(&mut self) {
        for descriptor in self.ring.iter() {
            descriptor
                .flags
                .fetch_and(txbd::FLAGS_WRAP, Ordering::SeqCst);
        }
        self.index = 0;
    }
}

impl smoltcp::phy::TxToken for TxToken<'_> {
    fn consume<R, F>(self, len: usize, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        // Safety: we ensure that smoltcp isn't exceeding the size of the buffer.
        // We know that the pointer is valid. Module inspection reveals that this is the
        // only mutable reference to the pointer; it's tracked through the descriptor
        // lifetimes.
        let buffer = unsafe {
            assert!(len <= self.mtu);
            let ptr = self.descriptor.data_buffer_pointer.load(Ordering::Relaxed) as *mut u8;
            core::slice::from_raw_parts_mut(ptr, len)
        };

        let result = f(buffer);

        self.descriptor
            .data_length
            .store(len as _, Ordering::Relaxed);
        self.descriptor.flags.fetch_or(
            txbd::FLAGS_READY | txbd::FLAGS_LAST_IN | txbd::FLAGS_TRANSMIT_CRC,
            Ordering::SeqCst,
        );
        self.ready.consume();
        *self.index = self.next;
        result
    }
}

impl smoltcp::phy::RxToken for RxToken<'_> {
    fn consume<R, F>(self, f: F) -> R
    where
        F: FnOnce(&[u8]) -> R,
    {
        // Safety: hardware will not exceed our maximum frame length. We know that
        // the pointer is valid; see discussion above.
        let buffer = unsafe {
            let len = self.descriptor.data_length.load(Ordering::Relaxed) as usize;
            assert!(len <= self.mtu);
            let ptr = self.descriptor.data_buffer_pointer.load(Ordering::Relaxed) as *mut u8;
            core::slice::from_raw_parts(ptr, len)
        };

        let result = f(buffer);
        self.descriptor
            .flags
            .fetch_or(rxbd::FLAGS_EMPTY, Ordering::SeqCst);
        self.ready.consume();
        *self.index = self.next;
        result
    }
}
