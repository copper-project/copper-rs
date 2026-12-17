//! Bake the animated triangle mesh into persistent, evenly spaced lamp tracks.
use std::{array, fmt::Write, fs};

const FRAMES: usize = 60;
type Path = [[f32; 2]; FRAMES];

struct Candidate {
    path: Path,
    rgb: [u8; 3],
    nearest: [f32; FRAMES],
    layers: u8,
}

fn candidates(line: &str) -> Vec<Candidate> {
    let hex = line.split_once("fill=\"#").unwrap().1;
    let rgb = array::from_fn(|i| u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).unwrap());
    let values = line
        .split_once("values=\"")
        .unwrap()
        .1
        .split('"')
        .next()
        .unwrap();
    let frames: Vec<[f32; 6]> = values
        .split(';')
        .map(|frame| {
            let mut coords = frame.split([',', ' ']);
            array::from_fn(|_| coords.next().unwrap().parse().unwrap())
        })
        .collect();
    assert_eq!(frames.len(), FRAMES + 1);
    assert_eq!(frames[0], frames[FRAMES]);

    // Smooth sharp changes in paw direction across the loop boundary too.
    let weights: [f32; 15] = array::from_fn(|i| (-0.5 * ((i as f32 - 7.) / 2.2).powi(2)).exp());
    let sum: f32 = weights.iter().sum();
    let smooth: [[f32; 6]; FRAMES] = array::from_fn(|t| {
        array::from_fn(|axis| {
            weights
                .iter()
                .enumerate()
                .map(|(i, w)| w * frames[(t + FRAMES + i - 7) % FRAMES][axis])
                .sum::<f32>()
                / sum
        })
    });
    // Fixed barycentric coordinates follow a facet even as it folds.
    let mut points = Vec::new();
    for a in 0..=8 {
        for b in 0..=8 - a {
            let path = smooth.map(|p| {
                let coord = |i: usize| {
                    (a as f32 * p[i] + b as f32 * p[i + 2] + (8 - a - b) as f32 * p[i + 4]) / 8.
                };
                [(coord(0) + 20.) * 0.21, (46. - coord(1)) * 0.21]
            });
            points.push(Candidate {
                path,
                rgb,
                nearest: [f32::MAX; FRAMES],
                layers: 0b11111,
            });
        }
    }
    points
}

fn main() {
    cu29_build::setup();
    for config in [
        "multi_copper.ron",
        "copperconfig.ron",
        "ground.ron",
        "logging.ron.in",
    ] {
        println!("cargo:rerun-if-changed={config}");
    }
    let file = "assets/cheetah/loop.svg";
    println!("cargo:rerun-if-changed={file}");
    // The first group carries the complete moving mesh. The second is a static logo flash.
    let svg = fs::read_to_string(file).unwrap();
    let mut pool: Vec<_> = svg
        .split_once("</g>")
        .unwrap()
        .0
        .lines()
        .filter(|line| line.starts_with("<polygon ") && line.contains("attributeName=\"points\""))
        .flat_map(candidates)
        .collect();
    let mut output = String::from("[\n");
    // Farthest-point order keeps the silhouette covered when the fleet shrinks.
    for slot in 0..200 {
        let index = if slot == 0 {
            pool.iter()
                .position(|p| p.path[0][0].abs() < 1. && p.path[0][1].abs() < 4.)
                .unwrap()
        } else {
            pool.iter()
                .enumerate()
                .max_by_key(|(_, p)| (p.nearest.iter().sum::<f32>() * 1000.) as u64)
                .unwrap()
                .0
        };
        let chosen = pool.swap_remove(index);
        let layer = chosen.layers.trailing_zeros();
        let z = [0., -1.35, 1.35, -2.7, 2.7][layer as usize];
        writeln!(output, "({:?}, {z:?}, {:?}),", chosen.rgb, chosen.path).unwrap();
        pool.retain_mut(|p| {
            for ((a, b), d) in p.path.iter().zip(chosen.path).zip(&mut p.nearest) {
                let dist2 = (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2);
                *d = d.min(dist2);
                if dist2 < 1.12 * 1.12 {
                    p.layers &= !(1 << layer);
                }
            }
            p.layers != 0
        });
    }
    output.push(']');
    fs::write(
        std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap()).join("cheetah.rs"),
        output,
    )
    .unwrap();
}
