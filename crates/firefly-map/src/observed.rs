//! Time-stamped ray evidence, shared by the fusion writer and immutable map readers.
use crate::{VoxelBox, grid::buffer::Buffer};
use nalgebra::Vector3;
use std::collections::HashMap;
use std::num::NonZeroU64;
use std::sync::Arc;
use std::time::Duration;

/// The last measurement supporting the cell's current classification (seconds).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Evidence {
    Unknown,
    Free(f64),
    Occupied(f64),
}

/// Age and spatial coverage are evaluated at the caller's measurement time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OnlineState {
    OutsideCoverage,
    Unknown,
    Free(f64),
    Occupied(f64),
    Expired(Evidence),
}

/// Fixed geometry, online surface evidence and collision clearance from one map view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CellSample {
    pub fixed_occupied: bool,
    pub online: OnlineState,
    pub collision: bool,
}

/// Compact 2-level copy-on-write evidence storage.
///
/// Each leaf page holds 512 `u16` cell codes (1 KB, covering 8 `u64` bitmask words),
/// grouped into 64-page chunks so snapshots are O(1) and per-frame copy-on-write
/// detaches only touched 1 KB pages. If a map ever holds more than 32,767 distinct
/// live timestamps simultaneously, storage promotes seamlessly to 64-bit cells.
#[cfg(feature = "depth")]
pub(crate) const EVIDENCE_PAGE_WORDS: usize = 8;
const EVIDENCE_PAGE_LEN: usize = 512;
const EVIDENCE_CHUNK_PAGES: usize = 64;
const OCCUPIED_BIT_16: u16 = 1 << 15;
const STAMP_MASK_16: u16 = !OCCUPIED_BIT_16;
const MAX_COMPACT_STAMPS: usize = STAMP_MASK_16 as usize;

/// Number of `8×8×8` 3D bricks along each axis for a ring buffer of `dims`.
#[inline]
#[must_use]
pub(crate) const fn brick_dims(dims: [usize; 3]) -> [usize; 3] {
    [
        dims[0].div_ceil(8),
        dims[1].div_ceil(8),
        dims[2].div_ceil(8),
    ]
}

/// Total padded slot capacity (`bnx * bny * bnz * 512`) for `8×8×8` brick storage.
#[inline]
#[must_use]
pub(crate) const fn brick_capacity(dims: [usize; 3]) -> usize {
    let [bx, by, bz] = brick_dims(dims);
    bx * by * bz * EVIDENCE_PAGE_LEN
}

/// Map local ring coordinates `(lx, ly, lz)` to a 3D brick address:
/// - `addr >> 9` = `8×8×8` brick (1 KB `EvidenceBuffer` page)
/// - `addr >> 6` = `4×4×4` sub-brick (`u64` bitmask word)
/// - `addr & 63` = voxel bit inside the `4×4×4` sub-brick
#[inline]
#[must_use]
pub(crate) const fn brick_address(local: [usize; 3], bnx: usize, bny: usize) -> usize {
    let brick = ((local[2] >> 3) * bny + (local[1] >> 3)) * bnx + (local[0] >> 3);
    let sub = (local[2] & 4) | ((local[1] & 4) >> 1) | ((local[0] & 4) >> 2);
    let bit = ((local[2] & 3) << 4) | ((local[1] & 3) << 2) | (local[0] & 3);
    (brick << 9) | (sub << 6) | bit
}

#[derive(Clone, Debug)]
struct Page16 {
    data: [u16; EVIDENCE_PAGE_LEN],
    uniform: Option<u16>,
}

#[derive(Clone, Debug)]
struct Chunk16 {
    pages: Vec<Arc<Page16>>,
    non_zero_pages: u64,
}

#[derive(Clone, Debug)]
struct CompactEvidence {
    chunks: Arc<Vec<Arc<Chunk16>>>,
    #[cfg(feature = "depth")]
    zero_page: Arc<Page16>,
    stamps: Arc<Vec<f64>>,
    last_stamp: Option<(u64, u16)>,
    min_stamp: Option<f64>,
    len: usize,
}

impl CompactEvidence {
    fn new(len: usize) -> Self {
        let total_pages = len.div_ceil(EVIDENCE_PAGE_LEN);
        let zero_page = Arc::new(Page16 {
            data: [0; EVIDENCE_PAGE_LEN],
            uniform: Some(0),
        });
        let full_chunk = Arc::new(Chunk16 {
            pages: vec![Arc::clone(&zero_page); EVIDENCE_CHUNK_PAGES],
            non_zero_pages: 0,
        });
        let full_chunks = total_pages / EVIDENCE_CHUNK_PAGES;
        let rem_pages = total_pages % EVIDENCE_CHUNK_PAGES;
        let mut chunks = vec![full_chunk; full_chunks];
        if rem_pages > 0 {
            chunks.push(Arc::new(Chunk16 {
                pages: vec![Arc::clone(&zero_page); rem_pages],
                non_zero_pages: 0,
            }));
        }
        Self {
            chunks: Arc::new(chunks),
            #[cfg(feature = "depth")]
            zero_page,
            stamps: Arc::new(Vec::new()),
            last_stamp: None,
            min_stamp: None,
            len,
        }
    }

    #[inline]
    fn get_code(&self, address: usize) -> u16 {
        debug_assert!(address < self.len);
        let page_idx = address / EVIDENCE_PAGE_LEN;
        let chunk = &self.chunks[page_idx / EVIDENCE_CHUNK_PAGES];
        let local_p = page_idx % EVIDENCE_CHUNK_PAGES;
        if chunk.non_zero_pages & (1_u64 << local_p) == 0 {
            return 0;
        }
        chunk.pages[local_p].data[address % EVIDENCE_PAGE_LEN]
    }

    #[inline]
    fn decode(&self, code: u16) -> Evidence {
        let id = code & STAMP_MASK_16;
        if id == 0 {
            return Evidence::Unknown;
        }
        let stamp = self.stamps[(id - 1) as usize];
        if code & OCCUPIED_BIT_16 == 0 {
            Evidence::Free(stamp)
        } else {
            Evidence::Occupied(stamp)
        }
    }

    fn intern(&mut self, stamp: f64) -> Option<u16> {
        let bits = stamp.to_bits();
        if let Some((cached_bits, id)) = self.last_stamp
            && cached_bits == bits
        {
            return Some(id);
        }
        if self.stamps.len() == MAX_COMPACT_STAMPS {
            self.compact_stamps();
            if self.stamps.len() >= MAX_COMPACT_STAMPS {
                return None;
            }
        }
        let stamps = Arc::make_mut(&mut self.stamps);
        stamps.push(stamp);
        let id = stamps.len() as u16;
        self.last_stamp = Some((bits, id));
        self.min_stamp = Some(self.min_stamp.map_or(stamp, |oldest| oldest.min(stamp)));
        Some(id)
    }

    fn compact_stamps(&mut self) {
        let old_stamps = Arc::clone(&self.stamps);
        let mut remap = vec![0_u16; old_stamps.len() + 1];
        let mut by_bits: HashMap<u64, u16> = HashMap::new();
        let mut new_stamps = Vec::new();
        let chunks = Arc::make_mut(&mut self.chunks);
        for chunk in chunks.iter_mut() {
            let mut non_zero = chunk.non_zero_pages;
            if non_zero == 0 {
                continue;
            }
            let chunk_mut = Arc::make_mut(chunk);
            while non_zero != 0 {
                let local_p = non_zero.trailing_zeros() as usize;
                non_zero &= non_zero - 1;
                let page = Arc::make_mut(&mut chunk_mut.pages[local_p]);
                let mut any_nonzero = false;
                for cell in &mut page.data {
                    let old_code = *cell;
                    let old_id = (old_code & STAMP_MASK_16) as usize;
                    if old_id == 0 {
                        continue;
                    }
                    any_nonzero = true;
                    let mut new_id = remap[old_id];
                    if new_id == 0 {
                        let stamp = old_stamps[old_id - 1];
                        let bits = stamp.to_bits();
                        new_id = *by_bits.entry(bits).or_insert_with(|| {
                            new_stamps.push(stamp);
                            new_stamps.len() as u16
                        });
                        remap[old_id] = new_id;
                    }
                    *cell = (old_code & OCCUPIED_BIT_16) | new_id;
                }
                if !any_nonzero {
                    page.uniform = Some(0);
                    chunk_mut.non_zero_pages &= !(1_u64 << local_p);
                } else if let Some(u) = page.uniform {
                    let old_id = (u & STAMP_MASK_16) as usize;
                    page.uniform = Some((u & OCCUPIED_BIT_16) | remap[old_id]);
                }
            }
        }
        self.min_stamp = new_stamps.iter().copied().reduce(f64::min);
        self.stamps = Arc::new(new_stamps);
        self.last_stamp = None;
    }

    fn set_code(&mut self, address: usize, code: u16) {
        let page_idx = address / EVIDENCE_PAGE_LEN;
        let chunk_idx = page_idx / EVIDENCE_CHUNK_PAGES;
        let local_p = page_idx % EVIDENCE_CHUNK_PAGES;
        let offset = address % EVIDENCE_PAGE_LEN;
        let chunk_ref = &self.chunks[chunk_idx];
        let is_zero_page = chunk_ref.non_zero_pages & (1_u64 << local_p) == 0;
        if is_zero_page && code == 0 {
            return;
        }
        if !is_zero_page && chunk_ref.pages[local_p].data[offset] == code {
            return;
        }
        let chunks = Arc::make_mut(&mut self.chunks);
        let chunk = Arc::make_mut(&mut chunks[chunk_idx]);
        let page = Arc::make_mut(&mut chunk.pages[local_p]);
        page.data[offset] = code;
        page.uniform = None;
        if code != 0 {
            chunk.non_zero_pages |= 1_u64 << local_p;
        }
    }

    #[cfg(feature = "depth")]
    fn fill_masked_pages(&mut self, page_mask: &[u64], visited: &[u64], code: u16) {
        let mut full_page: Option<Arc<Page16>> = None;
        let mut dir_mut: Option<&mut Vec<Arc<Chunk16>>> = None;
        for (chunk_idx, &chunk_bits) in page_mask.iter().enumerate() {
            if chunk_bits == 0 {
                continue;
            }
            let dir = if let Some(ref mut d) = dir_mut {
                &mut **d
            } else {
                let d = Arc::make_mut(&mut self.chunks);
                dir_mut = Some(d);
                dir_mut.as_deref_mut().expect("just set")
            };
            let mut slot_mut: Option<&mut Chunk16> = None;
            let mut bits = chunk_bits;
            while bits != 0 {
                let local_p = bits.trailing_zeros() as usize;
                bits &= bits - 1;
                let base_word = (chunk_idx * EVIDENCE_CHUNK_PAGES + local_p) * EVIDENCE_PAGE_WORDS;
                let words = &visited[base_word..base_word + EVIDENCE_PAGE_WORDS];
                let any = words[0]
                    | words[1]
                    | words[2]
                    | words[3]
                    | words[4]
                    | words[5]
                    | words[6]
                    | words[7];
                if any == 0 {
                    continue;
                }
                let chunk = if let Some(ref mut c) = slot_mut {
                    &mut **c
                } else {
                    let c = Arc::make_mut(&mut dir[chunk_idx]);
                    slot_mut = Some(c);
                    slot_mut.as_deref_mut().expect("just set")
                };
                chunk.non_zero_pages |= 1_u64 << local_p;
                let all = words[0]
                    & words[1]
                    & words[2]
                    & words[3]
                    & words[4]
                    & words[5]
                    & words[6]
                    & words[7];
                if all == u64::MAX {
                    let shared = full_page.get_or_insert_with(|| {
                        Arc::new(Page16 {
                            data: [code; EVIDENCE_PAGE_LEN],
                            uniform: Some(code),
                        })
                    });
                    chunk.pages[local_p] = Arc::clone(shared);
                    continue;
                }
                let page = Arc::make_mut(&mut chunk.pages[local_p]);
                page.uniform = None;
                let (groups, _) = page.data.as_chunks_mut::<64>();
                for (cells, &w) in groups.iter_mut().zip(words) {
                    if w == 0 {
                        continue;
                    }
                    if w == u64::MAX {
                        cells.fill(code);
                    } else {
                        let mut selected = w;
                        while selected != 0 {
                            cells[selected.trailing_zeros() as usize] = code;
                            selected &= selected - 1;
                        }
                    }
                }
            }
        }
    }

    #[cfg(feature = "depth")]
    #[inline]
    fn brick_is_non_zero(&self, brick_id: usize) -> bool {
        let chunk_idx = brick_id / EVIDENCE_CHUNK_PAGES;
        let local_p = brick_id % EVIDENCE_CHUNK_PAGES;
        self.chunks[chunk_idx].non_zero_pages & (1_u64 << local_p) != 0
    }

    #[cfg(feature = "depth")]
    fn clear_brick(&mut self, brick_id: usize) {
        let chunk_idx = brick_id / EVIDENCE_CHUNK_PAGES;
        let local_p = brick_id % EVIDENCE_CHUNK_PAGES;
        let bit = 1_u64 << local_p;
        if self.chunks[chunk_idx].non_zero_pages & bit == 0 {
            return;
        }
        let chunks = Arc::make_mut(&mut self.chunks);
        let chunk = Arc::make_mut(&mut chunks[chunk_idx]);
        if let Some(page) = Arc::get_mut(&mut chunk.pages[local_p]) {
            page.data.fill(0);
            page.uniform = Some(0);
        } else {
            chunk.pages[local_p] = Arc::clone(&self.zero_page);
        }
        chunk.non_zero_pages &= !bit;
    }

    #[cfg(feature = "depth")]
    fn clear_brick_masked(&mut self, brick_id: usize, mask: &[u64; EVIDENCE_PAGE_WORDS]) {
        let chunk_idx = brick_id / EVIDENCE_CHUNK_PAGES;
        let local_p = brick_id % EVIDENCE_CHUNK_PAGES;
        let bit = 1_u64 << local_p;
        let chunk_ref = &self.chunks[chunk_idx];
        if chunk_ref.non_zero_pages & bit == 0 {
            return;
        }
        let page_ref = &chunk_ref.pages[local_p];
        if page_ref.uniform == Some(0) {
            return;
        }
        let mut needs_clear = false;
        let (groups, _) = page_ref.data.as_chunks::<64>();
        'scan: for (cells, &m) in groups.iter().zip(mask) {
            let mut bits = m;
            while bits != 0 {
                if cells[bits.trailing_zeros() as usize] != 0 {
                    needs_clear = true;
                    break 'scan;
                }
                bits &= bits - 1;
            }
        }
        if !needs_clear {
            return;
        }
        let chunks = Arc::make_mut(&mut self.chunks);
        let chunk = Arc::make_mut(&mut chunks[chunk_idx]);
        let page = Arc::make_mut(&mut chunk.pages[local_p]);
        page.uniform = None;
        let (groups, _) = page.data.as_chunks_mut::<64>();
        for (cells, &m) in groups.iter_mut().zip(mask) {
            if m == u64::MAX {
                cells.fill(0);
            } else {
                let mut bits = m;
                while bits != 0 {
                    cells[bits.trailing_zeros() as usize] = 0;
                    bits &= bits - 1;
                }
            }
        }
    }

    fn to_wide(&self) -> Buffer<Option<NonZeroU64>> {
        let mut wide = Buffer::new(None, self.len);
        for address in 0..self.len {
            let code = self.get_code(address);
            if code != 0 {
                let packed = match self.decode(code) {
                    Evidence::Unknown => None,
                    Evidence::Free(t) => Some(pack(t, 0)),
                    Evidence::Occupied(t) => Some(pack(t, OCCUPIED_BIT)),
                };
                wide[address] = packed;
            }
        }
        wide
    }
}

#[derive(Clone, Debug)]
enum EvidenceStorage {
    Compact(CompactEvidence),
    Wide(Buffer<Option<NonZeroU64>>),
}

/// A writer owns the ring slots. Published views detach touched pages on subsequent writes.
#[derive(Clone, Debug)]
pub(crate) struct EvidenceBuffer(EvidenceStorage);

// Known timestamps are finite and nonnegative. One high bit stores the class;
// the low codes preserve both signed zeros and leave None available for unknown.
const OCCUPIED_BIT: u64 = 1 << 63;

fn pack(stamp: f64, class: u64) -> NonZeroU64 {
    debug_assert!(stamp.is_finite() && stamp >= 0.);
    let code = if stamp.is_sign_negative() {
        1
    } else {
        stamp.to_bits() + 2
    };
    NonZeroU64::new(class | code).expect("timestamp codes start at one")
}

impl EvidenceBuffer {
    #[must_use]
    pub(crate) fn new(cells: usize) -> Self {
        Self(EvidenceStorage::Compact(CompactEvidence::new(cells)))
    }

    fn len(&self) -> usize {
        match &self.0 {
            EvidenceStorage::Compact(c) => c.len,
            EvidenceStorage::Wide(w) => w.len(),
        }
    }

    pub(crate) fn set(&mut self, address: usize, evidence: Evidence) {
        match &mut self.0 {
            EvidenceStorage::Compact(compact) => match evidence {
                Evidence::Unknown => compact.set_code(address, 0),
                Evidence::Free(t) => {
                    if let Some(id) = compact.intern(t) {
                        compact.set_code(address, id);
                    } else {
                        let mut wide = compact.to_wide();
                        wide[address] = Some(pack(t, 0));
                        self.0 = EvidenceStorage::Wide(wide);
                    }
                }
                Evidence::Occupied(t) => {
                    if let Some(id) = compact.intern(t) {
                        compact.set_code(address, id | OCCUPIED_BIT_16);
                    } else {
                        let mut wide = compact.to_wide();
                        wide[address] = Some(pack(t, OCCUPIED_BIT));
                        self.0 = EvidenceStorage::Wide(wide);
                    }
                }
            },
            EvidenceStorage::Wide(wide) => {
                let packed = match evidence {
                    Evidence::Unknown => None,
                    Evidence::Free(t) => Some(pack(t, 0)),
                    Evidence::Occupied(t) => Some(pack(t, OCCUPIED_BIT)),
                };
                if wide[address] != packed {
                    wide[address] = packed;
                }
            }
        }
    }

    #[cfg(feature = "depth")]
    pub(crate) fn mark_free_pages(&mut self, page_mask: &[u64], visited: &[u64], measured_at: f64) {
        match &mut self.0 {
            EvidenceStorage::Compact(compact) => {
                if let Some(id) = compact.intern(measured_at) {
                    compact.fill_masked_pages(page_mask, visited, id);
                } else {
                    let mut wide = compact.to_wide();
                    wide.fill_masked(visited, Some(pack(measured_at, 0)));
                    self.0 = EvidenceStorage::Wide(wide);
                }
            }
            EvidenceStorage::Wide(wide) => {
                wide.fill_masked(visited, Some(pack(measured_at, 0)));
            }
        }
    }

    #[must_use]
    pub(crate) fn get(&self, address: usize) -> Evidence {
        match &self.0 {
            EvidenceStorage::Compact(compact) => compact.decode(compact.get_code(address)),
            EvidenceStorage::Wide(wide) => {
                let Some(value) = wide[address] else {
                    return Evidence::Unknown;
                };
                let code = value.get() & !OCCUPIED_BIT;
                let stamp = if code == 1 {
                    -0.
                } else {
                    f64::from_bits(code - 2)
                };
                if value.get() & OCCUPIED_BIT == 0 {
                    Evidence::Free(stamp)
                } else {
                    Evidence::Occupied(stamp)
                }
            }
        }
    }

    #[cfg(feature = "depth")]
    pub(crate) fn clear(&mut self) {
        let len = self.len();
        self.0 = EvidenceStorage::Compact(CompactEvidence::new(len));
    }

    #[cfg(feature = "depth")]
    #[inline]
    pub(crate) fn may_have_expired(&self, measured_at: f64, max_age: f64) -> bool {
        match &self.0 {
            EvidenceStorage::Compact(compact) => compact
                .min_stamp
                .is_some_and(|oldest| measured_at - oldest > max_age),
            EvidenceStorage::Wide(_) => true,
        }
    }

    #[cfg(feature = "depth")]
    #[inline]
    pub(crate) fn brick_is_non_zero(&self, brick_id: usize) -> bool {
        match &self.0 {
            EvidenceStorage::Compact(compact) => compact.brick_is_non_zero(brick_id),
            EvidenceStorage::Wide(_) => true,
        }
    }

    #[cfg(feature = "depth")]
    pub(crate) fn clear_brick(&mut self, brick_id: usize) {
        match &mut self.0 {
            EvidenceStorage::Compact(compact) => compact.clear_brick(brick_id),
            EvidenceStorage::Wide(wide) => {
                let start = brick_id * EVIDENCE_PAGE_LEN;
                wide.fill_range(start, start + EVIDENCE_PAGE_LEN, None);
            }
        }
    }

    #[cfg(feature = "depth")]
    pub(crate) fn clear_brick_masked(
        &mut self,
        brick_id: usize,
        mask: &[u64; EVIDENCE_PAGE_WORDS],
    ) {
        match &mut self.0 {
            EvidenceStorage::Compact(compact) => compact.clear_brick_masked(brick_id, mask),
            EvidenceStorage::Wide(wide) => {
                let base = brick_id * EVIDENCE_PAGE_LEN;
                for (w, &m) in mask.iter().enumerate() {
                    let mut bits = m;
                    while bits != 0 {
                        let idx = base + w * 64 + bits.trailing_zeros() as usize;
                        if wide[idx].is_some() {
                            wide[idx] = None;
                        }
                        bits &= bits - 1;
                    }
                }
            }
        }
    }

    /// Capture brick-indexed ring data anchored on global multiples of the dimensions.
    /// # Panics
    /// The dimensions must match the buffer and the metric resolution must be positive.
    #[must_use]
    pub(crate) fn snapshot(&self, resolution: f64, bounds: VoxelBox) -> ObservedSpace {
        let dims = bounds.dimensions();
        assert!(resolution.is_finite() && resolution > 0.);
        let dims_usize: [usize; 3] = dims.map(|n| usize::try_from(n).expect("positive bounds"));
        assert_eq!(brick_capacity(dims_usize), self.len());
        let bdims = brick_dims(dims_usize);
        ObservedSpace {
            resolution,
            bounds,
            dims,
            bnx: bdims[0],
            bny: bdims[1],
            cells: self.clone(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct ObservedSpace {
    pub(crate) resolution: f64,
    pub(crate) bounds: VoxelBox,
    dims: [i64; 3],
    bnx: usize,
    bny: usize,
    cells: EvidenceBuffer,
}

impl ObservedSpace {
    /// Build an immutable observation layer from global voxel coordinates. Omitted cells
    /// are unknown. A repeated coordinate takes its last value in input order.
    /// # Errors
    /// Rejects invalid resolution, overflowing dimensions, out-of-window cells and invalid stamps.
    pub fn from_voxels(
        resolution: f64,
        bounds: VoxelBox,
        voxels: impl IntoIterator<Item = ([i64; 3], Evidence)>,
    ) -> firefly_error::Result<Self> {
        let invalid =
            |msg| firefly_error::Error::new(firefly_error::ErrorKind::InvalidArgument, msg);
        if !resolution.is_finite() || resolution <= 0. {
            return Err(invalid("invalid observation resolution"));
        }
        let dims: [i64; 3] = bounds.dimensions();
        let dims_usize: [usize; 3] = [
            usize::try_from(dims[0]).map_err(|_| invalid("observation dimensions overflow"))?,
            usize::try_from(dims[1]).map_err(|_| invalid("observation dimensions overflow"))?,
            usize::try_from(dims[2]).map_err(|_| invalid("observation dimensions overflow"))?,
        ];
        let bdims = brick_dims(dims_usize);
        let len = bdims
            .into_iter()
            .try_fold(EVIDENCE_PAGE_LEN, usize::checked_mul)
            .ok_or_else(|| invalid("observation dimensions overflow"))?;
        let mut cells = EvidenceBuffer::new(len);
        for (g, evidence) in voxels {
            if !bounds.contains(g) {
                return Err(invalid("evidence outside observation window"));
            }
            if let Evidence::Free(t) | Evidence::Occupied(t) = evidence
                && (!t.is_finite() || t < 0.)
            {
                return Err(invalid("invalid observation time"));
            }
            cells.set(ring_address(g, dims, bdims[0], bdims[1]), evidence);
        }
        Ok(cells.snapshot(resolution, bounds))
    }
    #[must_use]
    pub fn sample(&self, point: Vector3<f64>, at: f64, max_age: Duration) -> OnlineState {
        if !point.iter().all(|v| v.is_finite()) {
            return OnlineState::OutsideCoverage;
        }
        let global: [i64; 3] = point.map(|v| (v / self.resolution).floor() as i64).into();
        self.state_at_index(global, at, max_age)
    }

    pub(crate) fn state_at_index(
        &self,
        global: [i64; 3],
        at: f64,
        max_age: Duration,
    ) -> OnlineState {
        if !self.bounds.contains(global) {
            return OnlineState::OutsideCoverage;
        }
        let evidence = self
            .cells
            .get(ring_address(global, self.dims, self.bnx, self.bny));
        let (stamp, state) = match evidence {
            Evidence::Unknown => return OnlineState::Unknown,
            Evidence::Free(stamp) => (stamp, OnlineState::Free(stamp)),
            Evidence::Occupied(stamp) => (stamp, OnlineState::Occupied(stamp)),
        };
        if !at.is_finite() || !stamp.is_finite() || stamp < 0. || at < stamp {
            OnlineState::Unknown
        } else if at - stamp > max_age.as_secs_f64() {
            OnlineState::Expired(evidence)
        } else {
            state
        }
    }
}

#[inline]
fn ring_address(global: [i64; 3], dims: [i64; 3], bnx: usize, bny: usize) -> usize {
    let local: [usize; 3] = [
        global[0].rem_euclid(dims[0]) as usize,
        global[1].rem_euclid(dims[1]) as usize,
        global[2].rem_euclid(dims[2]) as usize,
    ];
    brick_address(local, bnx, bny)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compact_evidence_preserves_classes_and_all_timestamp_bits() {
        let mut cells = EvidenceBuffer::new(2);
        for stamp in [-0., 0., f64::from_bits(1), 19.125, f64::MAX] {
            cells.set(0, Evidence::Free(stamp));
            cells.set(1, Evidence::Occupied(stamp));
            let (Evidence::Free(free), Evidence::Occupied(hit)) = (cells.get(0), cells.get(1))
            else {
                panic!("both observations must retain their class");
            };
            assert_eq!(free.to_bits(), stamp.to_bits());
            assert_eq!(hit.to_bits(), stamp.to_bits());
        }
        cells.set(1, Evidence::Unknown);
        assert_eq!(cells.get(1), Evidence::Unknown);
    }
    #[test]
    fn imported_evidence_uses_world_coordinates_across_the_ring_seam() {
        let bounds = VoxelBox::centered([-2, 1, 0], [4, 3, 2]).unwrap();
        let cell = [-3, 1, -1];
        let evidence = [(cell, Evidence::Free(3.)), (cell, Evidence::Occupied(4.))];
        let view = ObservedSpace::from_voxels(1., bounds, evidence).unwrap();
        let center = Vector3::from(cell).cast::<f64>() + Vector3::repeat(0.5);
        assert_eq!(
            view.sample(center, 4., Duration::ZERO),
            OnlineState::Occupied(4.)
        );
        assert!(
            ObservedSpace::from_voxels(1., bounds, [(bounds.end(), Evidence::Unknown)]).is_err()
        );
        assert!(
            ObservedSpace::from_voxels(1., bounds, [(cell, Evidence::Free(f64::NAN))]).is_err()
        );
    }

    #[test]
    fn evidence_is_frozen_at_publication_and_expires_at_read_time() {
        let mut writer = EvidenceBuffer::new(brick_capacity([4; 3]));
        let addr = brick_address([0, 0, 0], 1, 1);
        writer.set(addr, Evidence::Free(0.));
        let map = writer.snapshot(1., VoxelBox::centered([0; 3], [4; 3]).unwrap());
        writer.set(addr, Evidence::Occupied(2.));
        let age = Duration::from_secs(1);
        assert_eq!(
            map.sample(Vector3::repeat(0.5), 1., age),
            OnlineState::Free(0.)
        );
        assert_eq!(
            map.sample(Vector3::repeat(0.5), 2., age),
            OnlineState::Expired(Evidence::Free(0.))
        );
        assert_eq!(
            map.sample(Vector3::repeat(-0.5), 2., age),
            OnlineState::Unknown
        );
        assert_eq!(
            map.sample(Vector3::repeat(2.), 2., age),
            OnlineState::OutsideCoverage
        );
    }

    #[test]
    fn stamp_compaction_reclaims_dead_stamps_and_preserves_live_values() {
        let mut cells = EvidenceBuffer::new(brick_capacity([8; 3]));
        let a = brick_address([1, 2, 3], 1, 1);
        let b = brick_address([6, 5, 4], 1, 1);
        for i in 0..=MAX_COMPACT_STAMPS + 16 {
            cells.set(a, Evidence::Free(i as f64));
        }
        cells.set(b, Evidence::Occupied(42.5));
        let snap = cells.snapshot(1., VoxelBox::centered([4; 3], [8; 3]).unwrap());
        assert_eq!(
            cells.get(a),
            Evidence::Free((MAX_COMPACT_STAMPS + 16) as f64)
        );
        assert_eq!(cells.get(b), Evidence::Occupied(42.5));
        assert!(matches!(cells.0, EvidenceStorage::Compact(_)));
        cells.set(a, Evidence::Unknown);
        assert_eq!(
            snap.sample(
                Vector3::new(1.5, 2.5, 3.5),
                (MAX_COMPACT_STAMPS + 16) as f64,
                Duration::ZERO,
            ),
            OnlineState::Free((MAX_COMPACT_STAMPS + 16) as f64)
        );
    }
}
