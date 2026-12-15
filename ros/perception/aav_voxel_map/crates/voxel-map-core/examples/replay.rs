//! A recorded drive through the live map, as the node feeds it ([`Feed`]): the ms a
//! cloud, split into the cloud in (the points to `base_link` and `odom`, the road fit),
//! the map's insert, its rays and the band out; the heap the map holds, at most; and how
//! many bytes each cloud allocates (what a node's allocator must hand back).
//!
//! The clouds: `ros/perception/aav_voxel_map/tools/clouds_from_bag.py` (a bag with `/sensors/lidar/points` and
//! `/localization/odom/local`).
//!
//! `cargo run --release -p voxel-map-core --example replay -- CLOUDS.bin [clouds]`

use std::alloc::{GlobalAlloc, Layout, System};
use std::fs::File;
use std::io::{BufReader, Read};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

use voxel_map_core::{Feed, LiveRules, COSTMAP_LEVEL};
use voxels::{Body, CubeShape, Mount, Point, Pose2};

/// The system's allocator, counting the bytes held and handed out.
struct Counting;

static HELD: AtomicUsize = AtomicUsize::new(0);
static HANDED: AtomicUsize = AtomicUsize::new(0);
/// Allocations of 128 kB or more: the ones a Mac's allocator keeps as "large".
static LARGE: AtomicUsize = AtomicUsize::new(0);

// SAFETY: every call is passed straight to the system's allocator; only counts are added.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        HELD.fetch_add(layout.size(), Ordering::Relaxed);
        HANDED.fetch_add(layout.size(), Ordering::Relaxed);
        if layout.size() >= 128 << 10 {
            LARGE.fetch_add(1, Ordering::Relaxed);
        }
        // SAFETY: the caller's layout, as GlobalAlloc::alloc asks.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        HELD.fetch_sub(layout.size(), Ordering::Relaxed);
        // SAFETY: allocated by `alloc` above with this layout.
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        HELD.fetch_add(new_size, Ordering::Relaxed);
        HELD.fetch_sub(layout.size(), Ordering::Relaxed);
        HANDED.fetch_add(new_size, Ordering::Relaxed);
        if new_size >= 128 << 10 {
            LARGE.fetch_add(1, Ordering::Relaxed);
        }
        // SAFETY: as GlobalAlloc::realloc asks, passed on unchanged.
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static COUNTING: Counting = Counting;

fn f64s<const N: usize>(r: &mut impl Read) -> Option<[f64; N]> {
    let mut out = [0.0; N];
    for v in &mut out {
        let mut b = [0u8; 8];
        r.read_exact(&mut b).ok()?;
        *v = f64::from_le_bytes(b);
    }
    Some(out)
}

/// One cloud: stamp, pose in odom, its points in the lidar's frame (into `points`).
fn next(r: &mut impl Read, points: &mut Vec<Point>) -> Option<(f64, Pose2)> {
    let [t, x, y, yaw, _, _, _] = f64s::<7>(r)?;
    let mut n = [0u8; 4];
    r.read_exact(&mut n).ok()?;
    let n = u32::from_le_bytes(n) as usize;
    let mut bytes = vec![0u8; n * 12];
    r.read_exact(&mut bytes).ok()?;
    points.clear();
    points.extend(bytes.as_chunks::<12>().0.iter().map(|c| {
        let f = |i: usize| f64::from(f32::from_le_bytes([c[i], c[i + 1], c[i + 2], c[i + 3]]));
        Point::new(f(0), f(4), f(8))
    }));
    Some((t, Pose2 { x, y, yaw }))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let path = args.next().ok_or("usage: replay CLOUDS.bin [clouds]")?;
    let most: usize = args
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or(usize::MAX);
    let mut r = BufReader::new(File::open(&path)?);
    let mut magic = [0u8; 8];
    r.read_exact(&mut magic)?;
    if &magic != b"AAVCLD1\n" {
        return Err(format!("{path}: not a clouds file").into());
    }
    let c = f64s::<12>(&mut r).ok_or("short header")?;
    let shape = CubeShape {
        body: Body {
            back: c[6],
            front: c[7],
            half_width: c[8],
        },
        min_height: c[9],
        max_height: c[10],
        range_max: c[11],
        ..CubeShape::default()
    };
    let mut feed = Feed::new(
        shape,
        Mount::new([c[0], c[1], c[2]], [c[3], c[4], c[5]]),
        LiveRules::default(),
    );
    let mut points = Vec::new();
    let mut split = [0.0f64; 5];
    let (mut ms, mut times) = (Vec::new(), 0usize);
    let (base, mut peak) = (HELD.load(Ordering::Relaxed), 0usize);
    let (mut handed, mut large) = (0usize, 0usize);
    let (mut rays, mut cubes, mut used) = (0usize, 0usize, 0usize);
    while times < most {
        let Some((t, pose)) = next(&mut r, &mut points) else {
            break;
        };
        let (h0, l0) = (
            HANDED.load(Ordering::Relaxed),
            LARGE.load(Ordering::Relaxed),
        );
        let start = Instant::now();
        let added = feed.add(&points, pose, t);
        ms.push(start.elapsed().as_secs_f64() * 1e3);
        // The first 50 clouds fill the buffers: count the steady drive after them.
        if times >= 50 {
            handed += HANDED.load(Ordering::Relaxed) - h0;
            large += LARGE.load(Ordering::Relaxed) - l0;
        }
        let t = added.times;
        for (sum, part) in split
            .iter_mut()
            .zip([t.cloud_in, t.insert, t.rays, t.upkeep, t.band])
        {
            *sum += part.as_secs_f64() * 1e3;
        }
        rays += added.rays;
        used += added.points;
        cubes += feed.cubes().len();
        peak = peak.max(HELD.load(Ordering::Relaxed).saturating_sub(base));
        times += 1;
    }
    let n = ms.len().max(1);
    let steady = n.saturating_sub(50).max(1);
    let mut sorted = ms.clone();
    sorted.sort_by(f64::total_cmp);
    let mb = |b: usize| b as f64 / 1e6;
    println!(
        "{n} clouds: {:.2} ms a cloud (median {:.2}, 95 % {:.2}, worst {:.2}); {} points, {} rays, {} cubes a cloud",
        ms.iter().sum::<f64>() / n as f64,
        sorted[n / 2],
        sorted[n * 95 / 100],
        sorted[n - 1],
        used / n,
        rays / n,
        cubes / n
    );
    println!(
        "heap: {:.1} MB at the end, {:.1} MB at most; after the first 50: {:.2} MB handed out a cloud, {:.1} large (128 kB+) allocations a cloud",
        mb(HELD.load(Ordering::Relaxed).saturating_sub(base)),
        mb(peak),
        mb(handed / steady),
        large as f64 / steady as f64
    );
    println!(
        "parts, ms a cloud: in {:.2}, insert {:.2}, rays {:.2}, halve and forget {:.2}, band {:.2} ",
        split[0] / n as f64,
        split[1] / n as f64,
        split[2] / n as f64,
        split[3] / n as f64,
        split[4] / n as f64
    );
    println!(
        "{} blocks; {} voxels at {COSTMAP_LEVEL}",
        feed.live.map.block_count(),
        feed.live.map.each(COSTMAP_LEVEL).count()
    );
    Ok(())
}
