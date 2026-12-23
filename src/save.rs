//! Single sparse world save. The grid origin is explicit because active terrain
//! follows the player with hysteresis. All numeric words are little endian.
use crate::{
    forest::Fall,
    game::{Game, CAP, LIFT, REACH},
    machine::Pose,
    terrain::{HALF, STEP},
};
use glam::Vec2;
use std::{
    env,
    f32::consts::{PI, TAU},
    fs::{self, File},
    io::{ErrorKind, Write},
    mem::size_of,
    path::PathBuf,
};

// The on-disk signature identifies the existing world format, independent of the window title.
const MAGIC: [u8; 8] = *b"SORALA\0\x02";
const FILENAME: &str = "maailma.sav";
const CORRUPT: &str = "Maailman tallennustiedosto on vioittunut.";
const INVALID: &str = "Maailman tiedoissa on virheellisiä arvoja.";
const EDIT_BYTES: usize = 2 * size_of::<i32>() + 3 * size_of::<f32>();
const FALL_BYTES: usize = 2 * size_of::<i32>() + 6 * size_of::<f32>();
// Consecutive cell indices must still round-trip through f32 positions.
const EXACT_CELLS: u32 = 1 << f32::MANTISSA_DIGITS;

fn checksum(data: &[u8]) -> u32 {
    data.iter()
        .fold(2166136261, |n, &b| (n ^ b as u32).wrapping_mul(16777619))
}

fn position(p: Vec2) -> bool {
    p.is_finite() && (p.abs().max_element() + HALF) / STEP < EXACT_CELLS as f32
}

fn valid(g: &Game, origin: Vec2) -> bool {
    position(origin)
        && (origin / 8.).fract() == Vec2::ZERO
        && position(g.pos)
        && g.walker.is_none_or(position)
        && !(g.dozer_active && g.walker.is_some())
        && (g.focus() - origin).abs().max_element() <= 5.1
        && position(g.dozer.pos)
        && g.dozer.yaw.abs() <= PI
        && g.dozer.travel.is_finite()
        && g.dozer.turn_distance.is_finite()
        && (-0.5..=1.45).contains(&g.dozer.lift)
        && g.dozer.tilt.abs() <= 0.24
        && g.dozer.angle.abs() <= 0.5
        && g.look.is_finite()
        && g.yaw.abs() <= PI
        && g.slew.abs() <= TAU
        && g.travel.is_finite()
        && g.turn_distance.is_finite()
        && g.pose.boom.abs() <= TAU
        && g.pose.stick.abs() <= TAU
        && g.pose.bucket.abs() <= PI
        && (REACH[0]..=REACH[1]).contains(&g.reach)
        && (LIFT[0]..=LIFT[1]).contains(&g.lift)
        && g.tilt.abs() <= 0.61
        && g.bucket.lanes.iter().all(|v| v.is_finite() && *v >= 0.)
        && (0.0..=CAP + 0.00001).contains(&g.load())
        && (0.0..=3.0).contains(&g.cool)
        && g.elapsed.is_finite()
        && g.elapsed >= 0.
        && g.ground.remaining <= 96
}

fn valid_edits(edits: &[([i32; 2], [f32; 3])]) -> bool {
    edits.is_sorted_by(|a, b| a.0 < b.0)
        && edits.iter().all(|&(key, [h, bed, print])| {
            key.iter().all(|x| x.unsigned_abs() < EXACT_CELLS)
                && h.abs().max(bed.abs()) / STEP < EXACT_CELLS as f32
                && h >= bed
                && (0.0..=1.0).contains(&print)
        })
}

fn valid_fall(key: [i32; 2], fall: &Fall) -> bool {
    let extent = EXACT_CELLS as f32 * STEP;
    key.iter()
        .all(|&x| (-extent..extent).contains(&(x as f32 * crate::forest::CELL)))
        && fall.shift.is_finite()
        && fall.shift.length() <= crate::forest::MAX_SHIFT + 1e-4
        && fall.direction.is_finite()
        && fall.direction.is_normalized()
        && (0.0..=PI).contains(&fall.angle)
        && (0.0..=10.).contains(&fall.speed)
}

fn record_bytes(edits: usize, falls: usize) -> Option<usize> {
    edits
        .checked_mul(EDIT_BYTES)?
        .checked_add(falls.checked_mul(FALL_BYTES)?)
}

fn encode(g: &Game) -> Result<Vec<u8>, String> {
    // Resolve only the material already in flight. The running world and
    // bucket must not change when a player presses save during discharge.
    let mut snapshot;
    let g = if g.grains.is_empty() {
        g
    } else {
        snapshot = g.clone();
        for _ in 0..600 {
            snapshot.transit(1. / 60.);
            if snapshot.grains.is_empty() {
                break;
            }
        }
        if !snapshot.grains.is_empty() {
            return Err("Maa-aineksen laskeutuminen ei valmistunut.".into());
        }
        &snapshot
    };
    let origin = g.ground.origin;
    if !valid(g, origin) {
        return Err(INVALID.into());
    }
    let edits = g.ground.edits();
    if !valid_edits(&edits) {
        return Err(INVALID.into());
    }
    let falls = &g.ground.fallen;
    let edit_count = u32::try_from(edits.len()).map_err(|_| INVALID)?;
    let fall_count = u32::try_from(falls.len()).map_err(|_| INVALID)?;
    let capacity = record_bytes(edits.len(), falls.len())
        .and_then(|n| n.checked_add(176))
        .ok_or(INVALID)?;
    let mut bytes = Vec::new();
    bytes
        .try_reserve_exact(capacity)
        .map_err(|e| e.to_string())?;
    bytes.extend_from_slice(&MAGIC);
    for value in [
        STEP,
        origin.x,
        origin.y,
        g.pos.x,
        g.pos.y,
        g.yaw,
        g.slew,
        g.travel,
        g.turn_distance,
        g.pose.boom,
        g.pose.stick,
        g.pose.bucket,
        g.reach,
        g.lift,
        g.tilt,
        g.elapsed,
        g.cool,
        g.look,
    ] {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    for value in g.bucket.lanes {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    for value in [
        g.dozer.pos.x,
        g.dozer.pos.y,
        g.dozer.yaw,
        g.dozer.travel,
        g.dozer.turn_distance,
        g.dozer.lift,
        g.dozer.tilt,
        g.dozer.angle,
    ] {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    bytes.extend_from_slice(&u32::from(g.dozer.float).to_le_bytes());
    bytes.extend_from_slice(&g.ground.remaining.to_le_bytes());
    // A single tag excludes conflicting driver and pedestrian states on disk.
    let control = if g.dozer_active {
        2u32
    } else {
        u32::from(g.walker.is_some())
    };
    bytes.extend_from_slice(&control.to_le_bytes());
    if let Some(p) = g.walker {
        bytes.extend_from_slice(&p.x.to_le_bytes());
        bytes.extend_from_slice(&p.y.to_le_bytes());
    }
    bytes.extend_from_slice(&edit_count.to_le_bytes());
    bytes.extend_from_slice(&fall_count.to_le_bytes());
    for (key, values) in edits {
        for coord in key {
            bytes.extend_from_slice(&coord.to_le_bytes());
        }
        for value in values {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
    }
    // BTreeMap iteration guarantees a strict lattice order for tree records.
    for (&key, fall) in falls {
        if !valid_fall(key, fall) {
            return Err(INVALID.into());
        }
        for coord in key {
            bytes.extend_from_slice(&coord.to_le_bytes());
        }
        for value in [
            fall.direction.x,
            fall.direction.y,
            fall.angle,
            fall.speed,
            fall.shift.x,
            fall.shift.y,
        ] {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
    }
    bytes.extend_from_slice(&checksum(&bytes).to_le_bytes());
    Ok(bytes)
}

struct Reader<'a>(&'a [u8]);

impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> Result<[u8; N], &'static str> {
        let (word, rest) = self.0.split_first_chunk().ok_or(CORRUPT)?;
        self.0 = rest;
        Ok(*word)
    }
    fn scalar(&mut self) -> Result<f32, &'static str> {
        Ok(f32::from_le_bytes(self.take()?))
    }
    fn point(&mut self) -> Result<Vec2, &'static str> {
        Ok(Vec2::new(self.scalar()?, self.scalar()?))
    }
}

pub(crate) fn decode(bytes: &[u8]) -> Result<Game, String> {
    let (data, trailer) = bytes.split_last_chunk().ok_or(CORRUPT)?;
    if checksum(data) != u32::from_le_bytes(*trailer) {
        return Err(CORRUPT.into());
    }
    let mut r = Reader(data);
    if r.take::<8>()? != MAGIC || r.scalar()? != STEP {
        return Err("Tallennuksen versio ei vastaa tätä peliä.".into());
    }
    let origin = r.point()?;
    let mut g = Game::new();
    g.pos = r.point()?;
    g.yaw = r.scalar()?;
    g.slew = r.scalar()?;
    g.travel = r.scalar()?;
    g.turn_distance = r.scalar()?;
    g.pose = Pose {
        boom: r.scalar()?,
        stick: r.scalar()?,
        bucket: r.scalar()?,
    };
    g.reach = r.scalar()?;
    g.lift = r.scalar()?;
    g.tilt = r.scalar()?;
    g.elapsed = r.scalar()?;
    g.cool = r.scalar()?;
    g.look = r.scalar()?;
    for lane in &mut g.bucket.lanes {
        *lane = r.scalar()?;
    }
    g.dozer.pos = r.point()?;
    g.dozer.yaw = r.scalar()?;
    g.dozer.travel = r.scalar()?;
    g.dozer.turn_distance = r.scalar()?;
    g.dozer.lift = r.scalar()?;
    g.dozer.tilt = r.scalar()?;
    g.dozer.angle = r.scalar()?;
    g.dozer.float = match u32::from_le_bytes(r.take()?) {
        0 => false,
        1 => true,
        _ => return Err(INVALID.into()),
    };
    g.ground.remaining = u32::from_le_bytes(r.take()?);
    (g.walker, g.dozer_active) = match u32::from_le_bytes(r.take()?) {
        0 => (None, false),
        1 => (Some(r.point()?), false),
        2 => (None, true),
        _ => return Err(INVALID.into()),
    };
    if !valid(&g, origin) {
        return Err(INVALID.into());
    }

    // Validate the full size before using a file-supplied count to allocate.
    let count = u32::from_le_bytes(r.take()?) as usize;
    let falls = u32::from_le_bytes(r.take()?) as usize;
    if record_bytes(count, falls) != Some(r.0.len()) {
        return Err(CORRUPT.into());
    }
    let mut edits = Vec::new();
    edits.try_reserve_exact(count).map_err(|e| e.to_string())?;
    for _ in 0..count {
        let key = [i32::from_le_bytes(r.take()?), i32::from_le_bytes(r.take()?)];
        edits.push((key, [r.scalar()?, r.scalar()?, r.scalar()?]));
    }
    if !valid_edits(&edits) {
        return Err(INVALID.into());
    }
    let mut previous = None;
    for _ in 0..falls {
        let key = [i32::from_le_bytes(r.take()?), i32::from_le_bytes(r.take()?)];
        let fall = Fall {
            direction: r.point()?,
            angle: r.scalar()?,
            speed: r.scalar()?,
            shift: r.point()?,
        };
        if previous.is_some_and(|last| last >= key) || !valid_fall(key, &fall) {
            return Err(INVALID.into());
        }
        g.ground.fallen.insert(key, fall);
        previous = Some(key);
    }
    g.ground.restore(origin, edits);
    g.ground.dirty = true;
    g.align();
    Ok(g)
}

fn directory() -> Result<PathBuf, String> {
    let root = env::var_os("LOCALAPPDATA")
        .map(PathBuf::from)
        .filter(|p| p.is_absolute())
        .ok_or("Windowsin paikallista sovelluskansiota ei löytynyt.")?;
    Ok(root.join("Dirt RS"))
}

pub fn save(g: &Game) -> Result<(), String> {
    let bytes = encode(g)?;
    let dir = directory()?;
    fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let path = dir.join(FILENAME);
    let temp = path.with_extension(format!("{}.tmp", std::process::id()));
    let mut file = File::create_new(&temp).map_err(|e| e.to_string())?;
    let written = file.write_all(&bytes).and_then(|_| file.sync_all());
    drop(file);
    // Same-directory rename replaces the previous save only on success.
    written.and_then(|_| fs::rename(&temp, path)).map_err(|e| {
        let _ = fs::remove_file(temp);
        e.to_string()
    })
}

pub fn load(g: &mut Game) -> Result<(), String> {
    let bytes = match fs::read(directory()?.join(FILENAME)) {
        Ok(data) => data,
        Err(e) if e.kind() == ErrorKind::NotFound => return Ok(()),
        Err(e) => return Err(e.to_string()),
    };
    *g = decode(&bytes)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{earth::Bucket, terrain::VOLUME};

    #[test]
    fn distant_edits_and_load_survive_walking_away() {
        let mut g = Game::new();
        g.walker = None;
        g.dozer_active = false;
        let initial_size = encode(&g).unwrap().len();
        assert!(initial_size < 256);
        let parked = Vec2::new(-1440., 416.);
        g.pos = parked;
        g.ground.follow(parked);
        g.ground.deposit(parked + Vec2::X * 5., 0.41, 0.9);
        g.ground.tracks(parked, Vec2::X, 0.5);
        let parked_cells = g.ground.cells.clone();
        let parked_prints = g.ground.prints.clone();
        g.yaw = -1.;
        g.slew = 0.7;
        g.travel = -2.35;
        g.turn_distance = 1.52;
        g.pose.bucket = -2.87;
        g.tilt = 0.39;
        g.elapsed = 36.2;
        g.cool = 0.75;
        g.bucket.lanes = [0.12, 0.08, 0.04, 0.02, 0.01, 0.009, 0.002, 0.];
        g.align();
        let driving = decode(&encode(&g).unwrap()).unwrap();
        assert!(driving.walker.is_none());
        assert_eq!(driving.body, g.body);
        assert_eq!(driving.tip(), g.tip());
        assert_eq!(driving.tilt, g.tilt);
        assert_eq!(driving.bucket.lanes, g.bucket.lanes);

        // At +4.75 m from the patch centre, snapping to the nearest origin
        // again would move the active terrain. Restore the exact previous one.
        let far = Vec2::new(2048., -640.);
        g.ground.follow(far);
        g.walker = Some(far + Vec2::X * 4.75);
        g.ground.follow(g.walker.unwrap());
        g.look = -1.32;
        g.ground.deposit(far, 0.24, 0.84);
        let bytes = encode(&g).unwrap();
        assert_eq!(
            bytes.len(),
            initial_size + 8 + g.ground.edits().len() * EDIT_BYTES
        );
        let mut loaded = decode(&bytes).unwrap();
        assert_eq!(loaded.walker, g.walker);
        assert_eq!(loaded.look, g.look);
        assert_eq!(loaded.pos, parked);
        assert_eq!(loaded.yaw, g.yaw);
        assert_eq!(loaded.tilt, g.tilt);
        assert_eq!(loaded.bucket.lanes, g.bucket.lanes);
        assert_eq!(loaded.ground.origin, far);
        assert_eq!(loaded.ground.cells, g.ground.cells);
        assert_eq!(loaded.ground.remaining, g.ground.remaining);
        assert!(loaded.ground.dirty);
        assert_eq!(encode(&loaded).unwrap(), bytes);
        loaded.ground.follow(parked);
        assert_eq!(loaded.ground.cells, parked_cells);
        assert_eq!(loaded.ground.prints, parked_prints);
    }

    #[test]
    fn active_dozer_and_parked_excavator_round_trip() {
        let mut g = Game::new();
        g.walker = None;
        g.dozer_active = true;
        g.dozer.pos = Vec2::new(-65.25, 42.);
        g.dozer.yaw = -1.7;
        g.dozer.travel = 67.2;
        g.dozer.turn_distance = 1.94;
        g.dozer.lift = -0.37;
        g.dozer.tilt = -0.21;
        g.dozer.angle = 0.39;
        g.dozer.float = true;
        g.bucket.lanes[0] = 0.115;
        g.bucket.lanes[4] = 0.035;
        g.tilt = -0.41;
        g.ground.follow(g.dozer.pos);
        g.ground.deposit(g.dozer.pos + Vec2::X, 0.27, 0.74);
        g.align();
        let bytes = encode(&g).unwrap();
        let loaded = decode(&bytes).unwrap();
        assert!(loaded.dozer_active && loaded.walker.is_none());
        assert_eq!(loaded.focus(), g.dozer.pos);
        assert_eq!(loaded.dozer.pos, g.dozer.pos);
        assert_eq!(loaded.dozer.yaw, g.dozer.yaw);
        assert_eq!(loaded.dozer.travel, g.dozer.travel);
        assert_eq!(loaded.dozer.turn_distance, g.dozer.turn_distance);
        assert_eq!(loaded.dozer.lift, g.dozer.lift);
        assert_eq!(loaded.dozer.tilt, g.dozer.tilt);
        assert_eq!(loaded.dozer.angle, g.dozer.angle);
        assert!(loaded.dozer.float);
        assert_eq!(loaded.dozer.body, g.dozer.body);
        assert_eq!(loaded.pos, g.pos);
        assert_eq!(loaded.body, g.body);
        assert_eq!(loaded.tilt, g.tilt);
        assert_eq!(loaded.bucket.lanes, g.bucket.lanes);
        assert_eq!(encode(&loaded).unwrap(), bytes);
        g.walker = Some(g.dozer.pos);
        assert!(encode(&g).is_err());
        g.walker = None;
        g.dozer.lift = 1.46;
        assert!(encode(&g).is_err());
    }

    #[test]
    fn edited_ground_survives_walk_and_reload_fifty_metres_away() {
        // Follow the same path a quarter metre at a time in each direction,
        // crossing the streaming boundary repeatedly without jumping the grid.
        let mut g = Game::new();
        g.dozer_active = false;
        let here = Vec2::new(0., -2.5);
        let there = here - Vec2::X * 50.;
        let walk = |g: &mut Game, from: Vec2, to: Vec2| {
            for step in 0..=200 {
                let p = from.lerp(to, step as f32 / 200.);
                g.walker = Some(p);
                g.ground.follow(p);
            }
        };
        g.walker = Some(here);
        let original = g.ground.height(here);
        g.ground.deposit(here, 0.25, 0.86);
        let start_height = g.ground.height(here);
        assert!(start_height > original);
        walk(&mut g, here, there);
        let original = g.ground.height(there);
        g.ground.deposit(there, 0.35, 0.72);
        let end_height = g.ground.height(there);
        assert!(end_height > original);
        let mut returning = decode(&encode(&g).unwrap()).unwrap();
        assert_eq!(returning.walker, Some(there));
        assert_eq!(returning.ground.height(there), end_height);
        walk(&mut returning, there, here);
        assert_eq!(returning.ground.height(here), start_height);
        let mut revisiting = decode(&encode(&returning).unwrap()).unwrap();
        assert_eq!(revisiting.walker, Some(here));
        walk(&mut revisiting, here, there);
        assert_eq!(revisiting.ground.height(there), end_height);
        assert_eq!(revisiting.ground.edits(), g.ground.edits());
    }

    #[test]
    fn midair_save_settles_only_the_snapshot() {
        let mut g = Game::new();
        g.pose = crate::game::pose_for(5.8, 2.2, -1.08);
        g.bucket = Bucket::uniform(0.8);
        let initial = g.ground.cells.clone();
        for _ in 0..8 {
            g.unload(g.lip(), 1. / 60.);
        }
        let live = g.grains.len();
        let saved = decode(&encode(&g).unwrap()).unwrap();
        assert!(live > 0 && live == g.grains.len());
        assert_eq!(g.ground.cells, initial);
        assert!(saved.grains.is_empty());
        let delta = saved
            .ground
            .cells
            .iter()
            .zip(initial)
            .map(|(a, b)| a[0] as f64 - b[0] as f64)
            .sum::<f64>()
            * VOLUME as f64;
        assert!((delta + saved.load() as f64 - 0.8).abs() < 0.00002);
        for _ in 0..600 {
            g.transit(1. / 60.);
        }
        assert_eq!(saved.ground.cells, g.ground.cells);
        assert_eq!(saved.bucket.lanes, g.bucket.lanes);
    }

    #[test]
    fn falling_and_resting_trees_round_trip_after_edits() {
        let mut g = Game::start();
        g.ground.deposit(Vec2::ZERO, 0.21, 0.63);
        let empty = encode(&g).unwrap();
        let edits = g.ground.edits().len();
        let offset = empty.len() - 4 - edits * EDIT_BYTES - 8;
        assert_eq!(&empty[offset..offset + 8], &(edits as u64).to_le_bytes());
        let moving = Fall {
            direction: Vec2::new(0.6, -0.8),
            angle: 0.72,
            speed: 1.65,
            shift: Vec2::ZERO,
        };
        let resting = Fall {
            direction: Vec2::Y,
            angle: PI * 0.5,
            speed: 0.,
            shift: Vec2::new(1.33, -0.75),
        };
        g.ground.fallen.insert([46, 14], resting);
        g.ground.fallen.insert([-19, 62], moving);
        let bytes = encode(&g).unwrap();
        assert_eq!(bytes.len(), empty.len() + 2 * FALL_BYTES);
        assert_eq!(&bytes[offset + 4..offset + 8], &2u32.to_le_bytes());
        let loaded = decode(&bytes).unwrap();
        assert_eq!(loaded.ground.fallen, g.ground.fallen);
        assert_eq!(loaded.ground.edits(), g.ground.edits());
        assert_eq!(encode(&loaded).unwrap(), bytes);
    }

    #[test]
    fn invalid_tree_counts_keys_and_motion_are_rejected() {
        let mut g = Game::new();
        let tree = Fall {
            direction: Vec2::X,
            angle: PI,
            speed: 10.,
            shift: Vec2::ZERO,
        };
        g.ground.fallen.insert([-19, 62], tree);
        g.ground.fallen.insert([46, 62], tree);
        let bytes = encode(&g).unwrap();
        let end = bytes.len() - 4;
        let first = end - 2 * FALL_BYTES;
        let count = first - g.ground.edits().len() * EDIT_BYTES - 4;
        let invalid = |offset: usize, word: [u8; 4]| {
            let mut bad = bytes.clone();
            bad[offset..offset + 4].copy_from_slice(&word);
            let sum = checksum(&bad[..end]);
            bad[end..].copy_from_slice(&sum.to_le_bytes());
            assert!(decode(&bad).is_err());
        };
        invalid(count, u32::MAX.to_le_bytes());
        invalid(first, i32::MIN.to_le_bytes());
        invalid(first, 46i32.to_le_bytes()); // duplicate key
        invalid(first, 47i32.to_le_bytes()); // out of order
        invalid(first + 8, f32::NAN.to_le_bytes());
        invalid(first + 8, 0.5f32.to_le_bytes());
        invalid(first + 16, (PI + 0.01).to_le_bytes());
        invalid(first + 20, 10.1f32.to_le_bytes());
        invalid(first + 24, 13f32.to_le_bytes());
        invalid(first + 28, f32::INFINITY.to_le_bytes());
        invalid(first + 20, (-0.1f32).to_le_bytes());
        g.ground.fallen.insert(
            [46, 62],
            Fall {
                direction: Vec2::ZERO,
                ..tree
            },
        );
        assert!(encode(&g).is_err());
    }

    #[test]
    fn corrupt_or_inconsistent_data_is_rejected() {
        let mut g = Game::new();
        g.ground.deposit(Vec2::ZERO, 0.2, 0.78);
        let bytes = encode(&g).unwrap();
        let end = bytes.len() - 4;
        assert!(decode(&bytes[..bytes.len() - 1]).is_err());
        let mut damaged = bytes.clone();
        damaged[end - 1] ^= 1;
        assert!(decode(&damaged).is_err());
        let check_invalid = |mut bad: Vec<u8>| {
            let sum = checksum(&bad[..end]);
            bad[end..].copy_from_slice(&sum.to_le_bytes());
            assert!(decode(&bad).is_err());
        };
        let mut invalid_print = bytes.clone();
        invalid_print[end - 4..end].copy_from_slice(&f32::NAN.to_le_bytes());
        check_invalid(invalid_print);
        let mut duplicate = bytes.clone();
        let previous = end - 2 * EDIT_BYTES;
        duplicate.copy_within(previous..previous + 8, end - EDIT_BYTES);
        check_invalid(duplicate);
        let mut bad_count = bytes;
        let first = end - g.ground.edits().len() * EDIT_BYTES;
        bad_count[first - 8..first].copy_from_slice(&u64::MAX.to_le_bytes());
        check_invalid(bad_count);
        g.walker = Some(Vec2::splat(100.));
        assert!(encode(&g).is_err());
        g.walker = None;
        g.bucket.lanes[1] = -0.003;
        assert!(encode(&g).is_err());
        g.bucket.lanes[1] = 0.;
        g.tilt = f32::NAN;
        assert!(encode(&g).is_err());
    }
}
