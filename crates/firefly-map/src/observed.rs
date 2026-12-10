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
    fn fill_masked(&mut self, mask: &[u64], code: u16) {
        let total_pages = self.len.div_ceil(EVIDENCE_PAGE_LEN);
        let mut full_page: Option<Arc<Page16>> = None;
        let mut dir_mut: Option<&mut Vec<Arc<Chunk16>>> = None;
        for page_idx in 0..total_pages {
            let base_word = page_idx * EVIDENCE_PAGE_WORDS;
            let end_word = (base_word + EVIDENCE_PAGE_WORDS).min(mask.len());
            let words = &mask[base_word..end_word];
            let any = words.iter().fold(0_u64, |acc, &w| acc | w);
            if any == 0 {
                continue;
            }
            let chunk_idx = page_idx / EVIDENCE_CHUNK_PAGES;
            let local_p = page_idx % EVIDENCE_CHUNK_PAGES;
            let dir = if let Some(ref mut d) = dir_mut {
                &mut **d
            } else {
                let d = Arc::make_mut(&mut self.chunks);
                dir_mut = Some(d);
                dir_mut.as_deref_mut().expect("just set")
            };
            let chunk = Arc::make_mut(&mut dir[chunk_idx]);
            chunk.non_zero_pages |= 1_u64 << local_p;
            if words.len() == EVIDENCE_PAGE_WORDS
                && words.iter().all(|&w| w == u64::MAX)
                && (page_idx + 1) * EVIDENCE_PAGE_LEN <= self.len
            {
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

    #[cfg(feature = "depth")]
    fn clear_range(&mut self, start: usize, end: usize) {
        if start >= end {
            return;
        }
        let first_page = start / EVIDENCE_PAGE_LEN;
        let last_page = (end - 1) / EVIDENCE_PAGE_LEN;
        for page_idx in first_page..=last_page {
            let chunk_idx = page_idx / EVIDENCE_CHUNK_PAGES;
            let local_p = page_idx % EVIDENCE_CHUNK_PAGES;
            let bit = 1_u64 << local_p;
            if self.chunks[chunk_idx].non_zero_pages & bit == 0 {
                continue;
            }
            let page_start = page_idx * EVIDENCE_PAGE_LEN;
            let lo = start.saturating_sub(page_start);
            let hi = (end - page_start).min(EVIDENCE_PAGE_LEN);
            if lo == 0 && hi == EVIDENCE_PAGE_LEN {
                let chunks = Arc::make_mut(&mut self.chunks);
                let chunk = Arc::make_mut(&mut chunks[chunk_idx]);
                if let Some(page) = Arc::get_mut(&mut chunk.pages[local_p]) {
                    page.data.fill(0);
                    page.uniform = Some(0);
                } else {
                    chunk.pages[local_p] = Arc::clone(&self.zero_page);
                }
                chunk.non_zero_pages &= !bit;
            } else {
                let page_ref = &self.chunks[chunk_idx].pages[local_p];
                if page_ref.data[lo..hi].iter().all(|&c| c == 0) {
                    continue;
                }
                let chunks = Arc::make_mut(&mut self.chunks);
                let chunk = Arc::make_mut(&mut chunks[chunk_idx]);
                let page = Arc::make_mut(&mut chunk.pages[local_p]);
                page.data[lo..hi].fill(0);
                page.uniform = None;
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
    pub(crate) fn mark_free(&mut self, mask: &[u64], measured_at: f64) {
        match &mut self.0 {
            EvidenceStorage::Compact(compact) => {
                if let Some(id) = compact.intern(measured_at) {
                    compact.fill_masked(mask, id);
                } else {
                    let mut wide = compact.to_wide();
                    wide.fill_masked(mask, Some(pack(measured_at, 0)));
                    self.0 = EvidenceStorage::Wide(wide);
                }
            }
            EvidenceStorage::Wide(wide) => {
                wide.fill_masked(mask, Some(pack(measured_at, 0)));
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
    pub(crate) fn clear_range(&mut self, start: usize, end: usize) {
        match &mut self.0 {
            EvidenceStorage::Compact(compact) => compact.clear_range(start, end),
            EvidenceStorage::Wide(wide) => wide.fill_range(start, end, None),
        }
    }

    /// Capture x-fastest ring data anchored on global multiples of the dimensions.
    /// # Panics
    /// The dimensions must match the buffer and the metric resolution must be positive.
    #[must_use]
    pub(crate) fn snapshot(&self, resolution: f64, bounds: VoxelBox) -> ObservedSpace {
        let dims = bounds.dimensions();
        assert!(resolution.is_finite() && resolution > 0.);
        assert_eq!(
            dims.into_iter()
                .try_fold(1usize, |len, n| len.checked_mul(usize::try_from(n).ok()?)),
            Some(self.len())
        );
        ObservedSpace {
            resolution,
            bounds,
            dims,
            cells: self.clone(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct ObservedSpace {
    pub(crate) resolution: f64,
    pub(crate) bounds: VoxelBox,
    dims: [i64; 3],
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
        let len = dims
            .into_iter()
            .try_fold(1usize, |n, d| n.checked_mul(usize::try_from(d).ok()?))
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
            cells.set(ring_address(g, dims), evidence);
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
        let evidence = self.cells.get(ring_address(global, self.dims));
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

fn ring_address(global: [i64; 3], dims: [i64; 3]) -> usize {
    let [x, y, z]: [usize; 3] = std::array::from_fn(|i| global[i].rem_euclid(dims[i]) as usize);
    (z * dims[1] as usize + y) * dims[0] as usize + x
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
        let mut writer = EvidenceBuffer::new(64);
        writer.set(0, Evidence::Free(0.));
        let map = writer.snapshot(1., VoxelBox::centered([0; 3], [4; 3]).unwrap());
        writer.set(0, Evidence::Occupied(2.));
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
        let mut cells = EvidenceBuffer::new(8 * 8 * 8);
        let a = ring_address([1, 2, 3], [8; 3]);
        let b = ring_address([6, 5, 4], [8; 3]);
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
