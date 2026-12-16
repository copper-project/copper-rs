//! One continuous stereo stream for the fleet. The audio thread never waits for Bevy.
use super::{Drone, Show, formation::COUNT, rotors::Motors};
use bevy::{
    audio::{AddAudioSource, ChannelCount, SampleRate, Source},
    prelude::*,
};
use std::{
    f32::consts::TAU,
    sync::{Arc, Mutex},
    time::Duration,
};

const RATE: usize = 48000;
const BLOCK: usize = 128;
const TABLE: usize = 4096;
const ROTORS: usize = COUNT * 4;

#[derive(Clone, Copy, Default)]
struct Voice {
    step: f32,
    gain: Vec2,
    brightness: f32,
}

impl Voice {
    fn new(rpm: f32, offset: Vec3, right: Vec3) -> Self {
        let distance = offset.length();
        let pan = right.dot(offset.normalize_or_zero()) * 0.95;
        let stereo = Vec2::new((1. - pan).sqrt(), (1. + pan).sqrt());
        Self {
            step: rpm * TABLE as f32 / (60. * RATE as f32),
            gain: stereo * (0.065 * (rpm / 6000.).powi(2) / (1. + distance * distance).sqrt()),
            brightness: 1. / (1. + distance * 0.12),
        }
    }
}

type Bank = [Voice; ROTORS];

#[derive(Asset, TypePath, Resource, Clone)]
struct Swarm(Arc<Mutex<Bank>>);

pub fn plugin(app: &mut App) {
    app.add_audio_source::<Swarm>()
        .add_systems(Startup, setup)
        .add_systems(Update, listen.after(super::viewer::frame));
}

fn setup(mut commands: Commands, mut assets: ResMut<Assets<Swarm>>) {
    let swarm = Swarm(Arc::new(Mutex::new([Voice::default(); ROTORS])));
    commands.spawn(AudioPlayer(assets.add(swarm.clone())));
    commands.insert_resource(swarm);
}

fn listen(
    show: Res<Show>,
    swarm: Res<Swarm>,
    camera: Single<&Transform, With<Camera3d>>,
    drones: Query<(&Drone, &Transform, &Motors), Without<super::scene::Falling>>,
) {
    let mut voices = [Voice::default(); ROTORS];
    if !show.muted {
        for (drone, pose, motors) in &drones {
            for (i, rpm) in motors.rpm.into_iter().enumerate() {
                let hub = pose.transform_point(super::rotors::HUBS[i]);
                voices[4 * drone.0 + i] =
                    Voice::new(rpm, hub - camera.translation, *camera.right());
            }
        }
    }
    *swarm.0.lock().unwrap() = voices;
}

struct Mixer {
    swarm: Swarm,
    target: Bank,
    current: Bank,
    phases: [f32; ROTORS],
    wave: Vec<Vec2>,
    output: [f32; BLOCK * 2],
    index: usize,
    seed: u32,
    air: Vec2,
}

impl Decodable for Swarm {
    type Decoder = Mixer;

    fn decoder(&self) -> Mixer {
        // One revolution. Two blade passes dominate, with a weaker shaft tone
        // and higher harmonics that carry less far through the air.
        let wave = (0..TABLE)
            .map(|i| {
                let x = TAU * i as f32 / TABLE as f32;
                let low = 0.28 * x.sin() + (2. * x).sin() + 0.35 * (4. * x).sin();
                let high = (3..=16)
                    .map(|h| {
                        let k = h as f32;
                        (2. * k * x + k * k).sin() * 1.35 / k
                    })
                    .sum::<f32>();
                Vec2::new(low, high)
            })
            .collect();
        Mixer {
            swarm: self.clone(),
            target: [Voice::default(); ROTORS],
            current: [Voice::default(); ROTORS],
            phases: std::array::from_fn(|i| (i * 2531 % TABLE) as f32),
            wave,
            output: [0.; BLOCK * 2],
            index: BLOCK * 2,
            seed: 12345,
            air: Vec2::ZERO,
        }
    }
}

impl Mixer {
    fn render(&mut self) {
        if let Ok(voices) = self.swarm.0.try_lock() {
            self.target.copy_from_slice(&*voices);
        }
        self.output.fill(0.);
        let mut power = Vec2::ZERO;
        for ((v, target), phase) in self
            .current
            .iter_mut()
            .zip(&self.target)
            .zip(&mut self.phases)
        {
            if target.gain == Vec2::ZERO && v.gain.max_element() < 1e-7 {
                *v = Voice::default();
                continue;
            }
            if v.step == 0. {
                v.step = target.step;
            }
            if target.step > 0. {
                v.step += (target.step - v.step) * 0.15;
            }
            v.brightness += (target.brightness - v.brightness) * 0.12;
            let ramp = (target.gain - v.gain) * (0.12 / BLOCK as f32);
            for frame in self.output.as_chunks_mut::<2>().0 {
                *phase += v.step;
                if *phase >= TABLE as f32 {
                    *phase -= TABLE as f32;
                }
                let wave = self.wave[*phase as usize];
                let sample = wave.x + wave.y * v.brightness;
                v.gain += ramp;
                frame[0] += sample * v.gain.x;
                frame[1] += sample * v.gain.y;
            }
            power += v.gain * v.gain;
        }
        // Filtered rotor wash scales with the total acoustic power.
        let wash = Vec2::new(power.x.sqrt(), power.y.sqrt()) * 0.6;
        for frame in self.output.as_chunks_mut::<2>().0 {
            self.seed = self.seed.wrapping_mul(1664525).wrapping_add(1013904223);
            let noise = self.seed as i32 as f32 / i32::MAX as f32;
            self.air += (Vec2::splat(noise) - self.air) * Vec2::new(0.3, 0.04);
            for channel in 0..2 {
                let x = frame[channel] + (self.air.x - self.air.y) * wash[channel];
                frame[channel] = x / (1. + x.abs());
            }
        }
        self.index = 0;
    }
}

impl Iterator for Mixer {
    type Item = f32;
    fn next(&mut self) -> Option<f32> {
        if self.index == self.output.len() {
            self.render();
        }
        self.index += 1;
        Some(self.output[self.index - 1])
    }
}

impl Source for Mixer {
    fn current_span_len(&self) -> Option<usize> {
        None
    }
    fn channels(&self) -> ChannelCount {
        ChannelCount::new(2).unwrap()
    }
    fn sample_rate(&self) -> SampleRate {
        SampleRate::new(RATE as u32).unwrap()
    }
    fn total_duration(&self) -> Option<Duration> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_and_camera_orientation_shape_the_mix() {
        let near = Voice::new(6000., Vec3::X, Vec3::X);
        let far = Voice::new(6000., Vec3::X * 50., Vec3::X);
        let turned = Voice::new(6000., Vec3::X, Vec3::NEG_X);
        assert!(near.gain.y > near.gain.x);
        assert_eq!(near.gain.y, turned.gain.x);
        assert!(near.gain.y > far.gain.y * 20.);
        assert!(near.brightness > far.brightness);
    }

    #[test]
    fn blade_pass_pitch_tracks_rpm_and_mute_fades_to_silence() {
        let swarm = Swarm(Arc::new(Mutex::new([Voice::default(); ROTORS])));
        let mut mixer = swarm.decoder();
        for (rpm, expected, other) in [(6000., 200., 240.), (7200., 240., 200.)] {
            swarm.0.lock().unwrap()[0] = Voice::new(rpm, Vec3::Z, Vec3::X);
            // Let parameter smoothing settle before measuring a tenth of a second.
            mixer.by_ref().take(RATE / 2).for_each(drop);
            let samples: Vec<_> = mixer.by_ref().take(RATE / 5).step_by(2).collect();
            let amplitude = |hz: f32| {
                samples
                    .iter()
                    .enumerate()
                    .map(|(i, sample)| {
                        Vec2::from_angle(TAU * hz * i as f32 / RATE as f32) * *sample
                    })
                    .sum::<Vec2>()
                    .length()
            };
            assert!(amplitude(expected) > 10. * amplitude(other));
        }
        swarm.0.lock().unwrap()[0] = Voice::default();
        assert!(mixer.skip(RATE).take(1024).all(|s| s == 0.));
    }

    #[test]
    fn full_fleet_stays_in_range() {
        let bank = std::array::from_fn(|i| Voice::new(5800. + i as f32, Vec3::Z, Vec3::X));
        let swarm = Swarm(Arc::new(Mutex::new(bank)));
        let peak = swarm
            .decoder()
            .take(RATE * 2)
            .map(|s| {
                assert!(s.is_finite() && s.abs() < 1.);
                s.abs()
            })
            .fold(0_f32, f32::max);
        assert!(peak > 0.1);
    }
}
