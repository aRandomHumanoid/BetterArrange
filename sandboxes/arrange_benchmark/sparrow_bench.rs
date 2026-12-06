//! M3 benchmark runner for the sparrow candidate (Bambu Studio #12119's crate). Reads the
//! instance files written by OrcaSlicer's arrange_benchmark sandbox and writes placements.
//!
//!   sparrow_bench <instance.txt> <out.txt> <seconds per bed> [seed]

use sparrow_arrange::pack::{arrange_live, FilamentRules, ItemIn, Params};
use std::time::Instant;

fn points(fields: &[&str]) -> Vec<(f64, f64)> {
    let n: usize = fields[1].parse().unwrap();
    (0..n).map(|i| (fields[2 + 2 * i].parse().unwrap(), fields[3 + 2 * i].parse().unwrap())).collect()
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let text = std::fs::read_to_string(&args[1]).expect("instance file");
    let seconds: f64 = args[3].parse().unwrap();
    let seed: u64 = args.get(4).map(|s| s.parse().unwrap()).unwrap_or(0);
    let (mut bed_w, mut bed_h) = (0.0, 0.0);
    let mut rotations = false;
    let mut items: Vec<ItemIn> = Vec::new();
    for line in text.lines() {
        let f: Vec<&str> = line.split_whitespace().collect();
        match f.first().copied() {
            Some("bed") => { bed_w = f[1].parse().unwrap(); bed_h = f[2].parse().unwrap(); }
            Some("rotations") => rotations = f[1] == "1",
            Some("item") => items.push(ItemIn {
                outline: points(&f), openings: Vec::new(), fixed: false, bed_idx: -1, x: 0.0, y: 0.0, rotation: 0.0,
                allow_rotation: rotations, filaments: 0, tower: false,
            }),
            Some("hole") => items.last_mut().unwrap().openings.push(points(&f)),
            _ => {}
        }
    }
    let params = Params { bed_w, bed_h, max_beds: items.len() as i32, time_limit_s: seconds, seed, filaments: FilamentRules::default() };
    let start = Instant::now();
    let out = arrange_live(&params, &[], &items, &|| false, &|_, _| {}, &|_| {});
    let elapsed = start.elapsed().as_secs_f64();
    let mut text = format!("time_s {elapsed}\n");
    for o in &out {
        text += &format!("{} {} {} {}\n", o.bed_idx, o.x, o.y, o.rotation);
    }
    std::fs::write(&args[2], text).expect("output file");
}
