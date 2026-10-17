//! Voxel collision: Keen's HkUniformGridShape, a grid of 8 m cells holding one
//! BvCompressedMesh each, filled lazily by the game.
//!
//! The game fills cells two ways. Every 10 frames it asks for the cells missing around
//! the grids and characters near a voxel body (`GetMissingCellsInRange`) and sets them
//! from background jobs (`SetChild`). Cells still missing when a body reaches them are
//! requested through the blocking shape request handler, which Havok calls from inside
//! its collision detection. The shim makes that request before the step instead, for the
//! cells every dynamic body's swept AABB overlaps, then gives each voxel body one trimesh
//! collider per non-empty cell. The bookkeeping functions return what the real Havok
//! returns (checked with `native/abi-bench` scene `ugrid_api`).

use crate::abi::*;
use crate::shapes::{new_shape, shape, Kind, Shape};
use std::collections::{HashMap, HashSet};
use std::ffi::c_void;
use std::sync::Mutex;

pub type Cell = [i32; 3];

pub struct UGrid {
    pub count: Cell,
    pub size: f64,
    pub expand: f64,
    /// A missing cell has no entry; a known empty one maps to null
    pub cells: HashMap<Cell, usize>,
    /// Cells changed since the voxel bodies last synced their colliders
    pub dirty: HashSet<Cell>,
    pub hits: i32,
    pub request: Option<extern "C" fn(*mut c_void, i32)>,
}

impl UGrid {
    fn set(&mut self, c: Cell, child: *mut c_void) {
        self.cells.insert(c, child as usize);
        self.dirty.insert(c);
    }

    fn unset(&mut self, c: Cell) -> bool {
        let had = self.cells.remove(&c).is_some();
        if had {
            self.dirty.insert(c);
        }
        had
    }

    /// Cells from `min` to `max` inclusive, X fastest. Havok clamps the upper corner to the
    /// grid but not the lower one.
    fn range(&self, min: Cell, max: Cell) -> impl Iterator<Item = Cell> {
        let max = [0, 1, 2].map(|i| max[i].min(self.count[i] - 1));
        (min[2]..=max[2]).flat_map(move |z| {
            (min[1]..=max[1]).flat_map(move |y| (min[0]..=max[0]).map(move |x| [x, y, z]))
        })
    }

    pub fn in_bounds(&self, c: Cell) -> bool {
        (0..3).all(|i| c[i] >= 0 && c[i] < self.count[i])
    }

    pub fn cell_of_key(&self, k: u32) -> Cell {
        let k = k as i32;
        let (cx, cy) = (self.count[0].max(1), self.count[1].max(1));
        [k % cx, (k / cx) % cy, k / (cx * cy)]
    }

    /// Cells whose expanded box overlaps the local box `lo..hi`, clamped to the grid
    pub fn overlapping(&self, lo: [f64; 3], hi: [f64; 3]) -> Option<(Cell, Cell)> {
        let mut a = [0; 3];
        let mut b = [0; 3];
        for i in 0..3 {
            a[i] = (((lo[i] - self.expand) / self.size).floor() as i32).max(0);
            b[i] = (((hi[i] + self.expand) / self.size).floor() as i32).min(self.count[i] - 1);
            if a[i] > b[i] {
                return None;
            }
        }
        Some((a, b))
    }
}

pub unsafe fn ugrid<'a>(p: *mut c_void) -> Option<&'a Mutex<UGrid>> {
    if p.is_null() {
        return None;
    }
    match &shape(p).kind {
        Kind::UniformGrid(g) => Some(g),
        _ => None,
    }
}

fn cell(v: Vector3) -> Cell {
    [v.x as i32, v.y as i32, v.z as i32]
}

/// Writes up to `n` cells to `buf`, returns how many it wrote
fn write_cells(cells: impl Iterator<Item = Cell>, n: i32, buf: *mut c_void) -> i32 {
    let mut written = 0;
    for c in cells.take(n.max(0) as usize) {
        unsafe {
            (buf as *mut Vector3I)
                .add(written)
                .write_unaligned(Vector3I {
                    x: c[0],
                    y: c[1],
                    z: c[2],
                })
        };
        written += 1;
    }
    written as i32
}

fn with<R>(p: *mut c_void, default: R, f: impl FnOnce(&mut UGrid) -> R) -> R {
    match unsafe { ugrid(p) } {
        Some(g) => f(&mut g.lock().unwrap()),
        None => default,
    }
}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_Create(args: HkUniformGridShapeArgsPOD) -> *mut c_void {
    new_shape(
        Kind::UniformGrid(Box::new(Mutex::new(UGrid {
            count: [args.cells_x, args.cells_y, args.cells_z],
            size: args.cell_size as f64,
            expand: args.cell_expand as f64,
            cells: HashMap::new(),
            dirty: HashSet::new(),
            hits: 0,
            request: None,
        }))),
        0.0,
    )
}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_GetShapeCount(p: *mut c_void) -> i32 {
    with(p, 0, |g| {
        g.cells.values().filter(|c| **c != 0).count() as i32
    })
}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_SetChild(
    p: *mut c_void,
    x: i32,
    y: i32,
    z: i32,
    child: *mut c_void,
    _ref_policy: i32,
) {
    with(p, (), |g| g.set([x, y, z], child))
}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_GetChild(
    p: *mut c_void,
    x: i32,
    y: i32,
    z: i32,
) -> *mut c_void {
    with(p, 0, |g| g.cells.get(&[x, y, z]).copied().unwrap_or(0)) as *mut c_void
}

/// Havok leaves the cell known and empty, not missing.
#[no_mangle]
pub extern "C" fn HkUniformGridShape_RemoveChild(p: *mut c_void, x: i32, y: i32, z: i32) {
    with(p, (), |g| g.set([x, y, z], std::ptr::null_mut()))
}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_GetMissingCellsInRange(
    p: *mut c_void,
    min: Vector3,
    max: Vector3,
    n: i32,
    buf: *mut c_void,
) -> i32 {
    with(p, 0, |g| {
        let missing = g
            .range(cell(min), cell(max))
            .filter(|c| !g.cells.contains_key(c));
        write_cells(missing, n, buf)
    })
}

/// Drops the known cells in the range (empty ones too) and returns them, so the game can
/// build them again.
#[no_mangle]
pub extern "C" fn HkUniformGridShape_InvalidateRange(
    p: *mut c_void,
    min: Vector3,
    max: Vector3,
    n: i32,
    buf: *mut c_void,
) -> i32 {
    with(p, 0, |g| {
        let known: Vec<Cell> = g
            .range(cell(min), cell(max))
            .filter(|c| g.cells.contains_key(c))
            .collect();
        known.iter().for_each(|c| {
            g.unset(*c);
        });
        write_cells(known.into_iter(), n, buf)
    })
}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_InvalidateRangeImmediate(
    p: *mut c_void,
    min: Vector3I,
    max: Vector3I,
) {
    with(p, (), |g| {
        let known: Vec<Cell> = g
            .range([min.x, min.y, min.z], [max.x, max.y, max.z])
            .collect();
        known.into_iter().for_each(|c| {
            g.unset(c);
        });
    })
}

/// The missing cells a segment passes through (local coordinates), in the order a 3D DDA
/// visits them; Havok breaks ties toward Y, then Z, then X.
#[no_mangle]
pub extern "C" fn HkUniformGridShape_GetHitCellsInRange(
    p: *mut c_void,
    from: Vector3,
    to: Vector3,
    n: i32,
    buf: *mut c_void,
) -> i32 {
    with(p, 0, |g| {
        let a = [from.x as f64, from.y as f64, from.z as f64];
        let b = [to.x as f64, to.y as f64, to.z as f64];
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        if d.iter().all(|x| *x == 0.0) {
            return 0;
        }
        let mut c = a.map(|x| (x / g.size).floor() as i32);
        let end = b.map(|x| (x / g.size).floor() as i32);
        let step = d.map(|x| if x > 0.0 { 1 } else { -1 });
        let mut t_max = [0.0; 3];
        let mut t_delta = [0.0; 3];
        for i in 0..3 {
            if d[i] == 0.0 {
                t_max[i] = f64::INFINITY;
                t_delta[i] = f64::INFINITY;
            } else {
                let next = (c[i] + (step[i] > 0) as i32) as f64 * g.size;
                t_max[i] = (next - a[i]) / d[i];
                t_delta[i] = g.size / d[i].abs();
            }
        }
        let mut visited = vec![];
        loop {
            if g.in_bounds(c) && !g.cells.contains_key(&c) {
                visited.push(c);
            }
            if c == end || visited.len() >= n.max(0) as usize {
                break;
            }
            let i = if t_max[0] < t_max[1] && t_max[0] < t_max[2] {
                0
            } else if t_max[1] <= t_max[2] {
                1
            } else {
                2
            };
            if t_max[i] > 1.0 {
                break;
            }
            c[i] += step[i];
            t_max[i] += t_delta[i];
        }
        write_cells(visited.into_iter(), n, buf)
    })
}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_GetHitsAndClear(p: *mut c_void) -> i32 {
    with(p, 0, |g| std::mem::take(&mut g.hits))
}

/// Havok drops every cell; the game asks for them again as bodies come near.
#[no_mangle]
pub extern "C" fn HkUniformGridShape_DiscardLargeData(p: *mut c_void) {
    with(p, (), |g| {
        let known: Vec<Cell> = g.cells.keys().copied().collect();
        known.into_iter().for_each(|c| {
            g.unset(c);
        });
    })
}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_EnableExtendedCache(_p: *mut c_void) {}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_SetShapeRequestHandler(p: *mut c_void, cb: *mut c_void) {
    with(p, (), |g| {
        g.request = (!cb.is_null()).then(|| unsafe {
            std::mem::transmute::<*mut c_void, extern "C" fn(*mut c_void, i32)>(cb)
        })
    })
}

#[no_mangle]
pub extern "C" fn HkUniformGridShape_RemoveShapeRequestHandler(p: *mut c_void) {
    with(p, (), |g| g.request = None)
}

/// The shim never frees shapes, so the delete handler is never called.
#[no_mangle]
pub extern "C" fn HkUniformGridShape_SetDeleteHandler(_p: *mut c_void, _cb: *mut c_void) {}

// ---- shape batches of the blocking request ----

static BATCHES: Mutex<Option<HashMap<i32, Vec<(Cell, usize)>>>> = Mutex::new(None);

fn batch<R>(id: i32, f: impl FnOnce(&mut Vec<(Cell, usize)>) -> R) -> Option<R> {
    BATCHES
        .lock()
        .unwrap()
        .get_or_insert_with(HashMap::new)
        .get_mut(&id)
        .map(f)
}

#[no_mangle]
pub extern "C" fn HkShapeBatch_GetCount(id: i32) -> i32 {
    batch(id, |b| b.len() as i32).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn HkShapeBatch_GetInfo(id: i32, i: i32, out_pos: *mut c_void) {
    if let Some(c) = batch(id, |b| b.get(i as usize).map(|e| e.0)).flatten() {
        out(
            out_pos,
            Vector3I {
                x: c[0],
                y: c[1],
                z: c[2],
            },
        );
    }
}

#[no_mangle]
pub extern "C" fn HkShapeBatch_SetResult(id: i32, i: i32, s: *mut c_void) {
    batch(id, |b| {
        if let Some(e) = b.get_mut(i as usize) {
            e.1 = s as usize;
        }
    });
}

/// Calls the grid's blocking request handler for `cells` and stores what the game returns.
/// The caller must not hold BIG: the handler calls back into the shim from worker threads.
pub fn request(shape_ptr: *mut Shape, cells: Vec<Cell>) {
    let p = shape_ptr as *mut c_void;
    let Some(handler) = with(p, None, |g| g.request) else {
        return;
    };
    static NEXT: std::sync::atomic::AtomicI32 = std::sync::atomic::AtomicI32::new(1);
    let id = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    BATCHES
        .lock()
        .unwrap()
        .get_or_insert_with(HashMap::new)
        .insert(id, cells.into_iter().map(|c| (c, 0)).collect());
    handler(p, id);
    let results = BATCHES
        .lock()
        .unwrap()
        .get_or_insert_with(HashMap::new)
        .remove(&id)
        .unwrap_or_default();
    with(p, (), |g| {
        for (c, s) in results {
            g.set(c, s as *mut c_void);
        }
    });
}
