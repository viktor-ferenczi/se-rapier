//! Keen's HkGridShape: the collision shape of a cube grid. Each AddShapes call adds one
//! entry, the shapes of a block or of an armor segment, covering the cells min..max.
//! Blocks change by removing the entries over their cells and adding new ones.
//!
//! Shape key of child `c` of entry `e`: `e << CHILD_BITS | c`. The game treats grid keys
//! as opaque and decodes them only through the functions here (GetShapeMin,
//! GetChildBounds, the container iterator).

use crate::abi::*;
use crate::shapes::{new_shape, shape, Kind, Shape};
use std::collections::HashMap;
use std::ffi::c_void;

pub const CHILD_BITS: u32 = 4;
const NO_KEY: u32 = 0xFFFF_FFFF;

pub struct Entry {
    pub shapes: Vec<*mut Shape>,
    pub min: Vector3S,
    pub max: Vector3S,
}

pub struct GridData {
    pub cell: f64,
    /// Removed entries stay as None so the keys of the others don't change
    pub entries: Vec<Option<Entry>>,
    /// Entry index of every covered cell
    cells: HashMap<[i16; 3], u32>,
}

type Cell = [i16; 3];

fn cells_of(min: Vector3S, max: Vector3S) -> impl Iterator<Item = Cell> {
    (min.x..=max.x).flat_map(move |x| {
        (min.y..=max.y).flat_map(move |y| (min.z..=max.z).map(move |z| [x, y, z]))
    })
}

impl GridData {
    pub fn key(e: usize, c: usize) -> u32 {
        ((e as u32) << CHILD_BITS) | c as u32
    }

    /// The child shape of a key, if it is live
    pub fn child(&self, key: u32) -> Option<*mut Shape> {
        let e = self.entries.get((key >> CHILD_BITS) as usize)?.as_ref()?;
        e.shapes
            .get((key & ((1 << CHILD_BITS) - 1)) as usize)
            .copied()
    }

    fn entry_of_key(&self, key: u32) -> Option<&Entry> {
        self.child(key)?;
        self.entries[(key >> CHILD_BITS) as usize].as_ref()
    }

    /// The first live key at or after `key`
    pub fn key_from(&self, key: u32) -> u32 {
        let (mut e, mut c) = (
            (key >> CHILD_BITS) as usize,
            (key & ((1 << CHILD_BITS) - 1)) as usize,
        );
        while e < self.entries.len() {
            if let Some(entry) = &self.entries[e] {
                if c < entry.shapes.len() {
                    return Self::key(e, c);
                }
            }
            e += 1;
            c = 0;
        }
        NO_KEY
    }

    pub fn live(&self) -> impl Iterator<Item = (usize, &Entry)> {
        self.entries
            .iter()
            .enumerate()
            .filter_map(|(i, e)| e.as_ref().map(|e| (i, e)))
    }

    fn remove_at(&mut self, cell: Cell) -> Option<Entry> {
        let i = *self.cells.get(&cell)? as usize;
        let e = self.entries[i].take()?;
        for c in cells_of(e.min, e.max) {
            if self.cells.get(&c) == Some(&(i as u32)) {
                self.cells.remove(&c);
            }
        }
        Some(e)
    }
}

pub unsafe fn grid<'a>(p: *mut c_void) -> Option<&'a mut GridData> {
    if p.is_null() {
        return None;
    }
    match &mut shape(p).kind {
        Kind::Grid(g) => Some(g),
        _ => None,
    }
}

/// Writes shapes into HavokWrapper's HkManagedIntermediateBuffer.Native (Pack = 1): Buffer, capacity in bytes, bytes
/// written, and whether the buffer was allocated here (freed by
/// HkIntermediateBuffer_ReleaseUnmanaged).
#[repr(C, packed)]
struct IntermediateBuffer {
    buffer: *mut c_void,
    capacity: i32,
    size: i32,
    unmanaged: u8,
}

pub fn write_shapes(buf: *mut c_void, shapes: &[*mut Shape]) {
    write_buffer(buf, shapes)
}

/// Writes `items` into an intermediate buffer, allocating a bigger one when the managed
/// side's is too small.
pub fn write_buffer<T: Copy>(buf: *mut c_void, items: &[T]) {
    if buf.is_null() {
        return;
    }
    let b = unsafe { &mut *(buf as *mut IntermediateBuffer) };
    let bytes = std::mem::size_of_val(items);
    let mut target = b.buffer;
    if bytes > b.capacity as usize {
        target = Box::into_raw(vec![0u8; bytes].into_boxed_slice()) as *mut c_void;
        b.buffer = target;
        b.unmanaged = 1;
        UNMANAGED
            .lock()
            .unwrap()
            .get_or_insert_with(HashMap::new)
            .insert(target as usize, bytes);
    }
    unsafe { std::ptr::copy_nonoverlapping(items.as_ptr() as *const u8, target as *mut u8, bytes) };
    b.size = bytes as i32;
}

static UNMANAGED: std::sync::Mutex<Option<HashMap<usize, usize>>> = std::sync::Mutex::new(None);

#[no_mangle]
pub extern "C" fn HkIntermediateBuffer_ReleaseUnmanaged(p: *mut c_void) {
    if let Some(n) = UNMANAGED
        .lock()
        .unwrap()
        .get_or_insert_with(HashMap::new)
        .remove(&(p as usize))
    {
        drop(unsafe { Box::from_raw(std::ptr::slice_from_raw_parts_mut(p as *mut u8, n)) });
    }
}

#[no_mangle]
pub extern "C" fn HkGridShape_Create(cell: f32, _policy: i32) -> *mut c_void {
    new_shape(
        Kind::Grid(Box::new(GridData {
            cell: cell as f64,
            entries: vec![],
            cells: HashMap::new(),
        })),
        0.0,
    )
}

#[no_mangle]
pub extern "C" fn HkGridShape_AddShapes(
    p: *mut c_void,
    shapes: *mut c_void,
    count: u32,
    min: Vector3S,
    max: Vector3S,
) {
    let Some(g) = (unsafe { grid(p) }) else {
        return;
    };
    let list = if shapes.is_null() {
        vec![]
    } else {
        unsafe { std::slice::from_raw_parts(shapes as *const *mut Shape, count as usize) }.to_vec()
    };
    let i = g.entries.len() as u32;
    for c in cells_of(min, max) {
        g.cells.insert(c, i);
    }
    g.entries.push(Some(Entry {
        shapes: list,
        min,
        max,
    }));
}

// HkGridShape's RemoveResult and ShapeBounds are Pack = 1 structs: 13 and 12 bytes. A
// padded RemoveResult (14 bytes) wrote past the game's result array: its stack below 64
// removed blocks, the managed heap from 64 on (a crash splitting a grid).
#[repr(C, packed)]
#[derive(Clone, Copy)]
struct RemoveResult {
    min: Vector3S,
    max: Vector3S,
    removed: u8,
}

#[repr(C, packed)]
#[derive(Clone, Copy)]
struct ShapeBounds {
    min: Vector3S,
    max: Vector3S,
}

const _: () = assert!(std::mem::size_of::<RemoveResult>() == 13);
const _: () = assert!(std::mem::size_of::<ShapeBounds>() == 12);

unsafe fn positions<'a>(p: *mut c_void, n: u32) -> &'a [Vector3S] {
    if p.is_null() {
        &[]
    } else {
        std::slice::from_raw_parts(p as *const Vector3S, n as usize)
    }
}

#[no_mangle]
pub extern "C" fn HkGridShape_RemoveShapes(
    p: *mut c_void,
    pos: *mut c_void,
    count: u32,
    results: *mut c_void,
) {
    let Some(g) = (unsafe { grid(p) }) else {
        return;
    };
    for (i, c) in unsafe { positions(pos, count) }.iter().enumerate() {
        let r = match g.remove_at([c.x, c.y, c.z]) {
            Some(e) => RemoveResult {
                min: e.min,
                max: e.max,
                removed: 1,
            },
            None => RemoveResult {
                min: *c,
                max: *c,
                removed: 0,
            },
        };
        if !results.is_null() {
            unsafe { (results as *mut RemoveResult).add(i).write_unaligned(r) };
        }
    }
}

#[no_mangle]
pub extern "C" fn HkGridShape_GetCellRanges(
    p: *mut c_void,
    pos: *mut c_void,
    count: u32,
    results: *mut c_void,
) {
    let Some(g) = (unsafe { grid(p) }) else {
        return;
    };
    for (i, c) in unsafe { positions(pos, count) }.iter().enumerate() {
        let r = match g
            .cells
            .get(&[c.x, c.y, c.z])
            .and_then(|e| g.entries[*e as usize].as_ref())
        {
            Some(e) => ShapeBounds {
                min: e.min,
                max: e.max,
            },
            None => ShapeBounds { min: *c, max: *c },
        };
        if !results.is_null() {
            unsafe { (results as *mut ShapeBounds).add(i).write_unaligned(r) };
        }
    }
}

#[no_mangle]
pub extern "C" fn HkGridShape_GetShapeCount(p: *mut c_void) -> i32 {
    unsafe { grid(p) }.map_or(0, |g| g.live().map(|(_, e)| e.shapes.len() as i32).sum())
}

#[no_mangle]
pub extern "C" fn HkGridShape_GetCellSize(p: *mut c_void) -> f32 {
    unsafe { grid(p) }.map_or(0.0, |g| g.cell as f32)
}

#[no_mangle]
pub extern "C" fn HkGridShape_Contains(p: *mut c_void, x: i16, y: i16, z: i16) -> i32 {
    unsafe { grid(p) }.is_some_and(|g| g.cells.contains_key(&[x, y, z])) as i32
}

#[no_mangle]
pub extern "C" fn HkGridShape_GetShape(p: *mut c_void, pos: Vector3I, buf: *mut c_void) {
    let Some(g) = (unsafe { grid(p) }) else {
        return;
    };
    let c = [pos.x as i16, pos.y as i16, pos.z as i16];
    let shapes = g
        .cells
        .get(&c)
        .and_then(|e| g.entries[*e as usize].as_ref())
        .map(|e| e.shapes.clone())
        .unwrap_or_default();
    write_shapes(buf, &shapes);
}

#[no_mangle]
pub extern "C" fn HkGridShape_GetShapeInfoCount(p: *mut c_void) -> i32 {
    unsafe { grid(p) }.map_or(0, |g| g.live().count() as i32)
}

#[no_mangle]
pub extern "C" fn HkGridShape_GetShapeInfo(
    p: *mut c_void,
    index: i32,
    out_min: *mut c_void,
    out_max: *mut c_void,
    buf: *mut c_void,
) {
    let Some(g) = (unsafe { grid(p) }) else {
        return;
    };
    if let Some((_, e)) = g.live().nth(index.max(0) as usize) {
        out(out_min, e.min);
        out(out_max, e.max);
        write_shapes(buf, &e.shapes);
    }
}

#[no_mangle]
pub extern "C" fn HkGridShape_GetShapesInInterval(
    p: *mut c_void,
    min: Vector3,
    max: Vector3,
    buf: *mut c_void,
) {
    let Some(g) = (unsafe { grid(p) }) else {
        return;
    };
    let (a, b) = ([min.x, min.y, min.z], [max.x, max.y, max.z]);
    let shapes: Vec<*mut Shape> = g
        .live()
        .filter(|(_, e)| {
            let (lo, hi) = ([e.min.x, e.min.y, e.min.z], [e.max.x, e.max.y, e.max.z]);
            (0..3).all(|i| (lo[i] as f32) <= b[i] && (hi[i] as f32) >= a[i])
        })
        .flat_map(|(_, e)| e.shapes.iter().copied())
        .collect();
    write_shapes(buf, &shapes);
}

#[no_mangle]
pub extern "C" fn HkGridShape_GetShapeMin(p: *mut c_void, key: u32, out_min: *mut c_void) {
    if let Some(e) = unsafe { grid(p) }.and_then(|g| g.entry_of_key(key)) {
        out(out_min, e.min);
    }
}

#[no_mangle]
pub extern "C" fn HkGridShape_GetChildBounds(
    p: *mut c_void,
    key: u32,
    out_min: *mut c_void,
    out_max: *mut c_void,
) {
    if let Some(e) = unsafe { grid(p) }.and_then(|g| g.entry_of_key(key)) {
        out(
            out_min,
            Vector3I {
                x: e.min.x as i32,
                y: e.min.y as i32,
                z: e.min.z as i32,
            },
        );
        out(
            out_max,
            Vector3I {
                x: e.max.x as i32,
                y: e.max.y as i32,
                z: e.max.z as i32,
            },
        );
    }
}

#[no_mangle]
pub extern "C" fn HkGridShape_SetDebugRigidBody(_p: *mut c_void, _body: *mut c_void) {}

#[no_mangle]
pub extern "C" fn HkGridShape_SetDebugDraw(_p: *mut c_void, _on: u8) {}
