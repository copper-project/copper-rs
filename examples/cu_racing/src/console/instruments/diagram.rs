//! Instrument artwork in logical pixels. Front up in plan, left in profile.
use super::{REFERENCE, TRACK, rect};
use bevy::prelude::*;

const BODY: Color = Color::srgb_u8(167, 179, 207);
const SEAM: Color = Color::srgb_u8(81, 91, 119);
const GLASS: Color = Color::srgb_u8(29, 38, 58);

#[derive(Component)]
pub(in crate::console) enum MovingPart {
    Wheel(usize),
    Profile,
    Arrow,
}

fn stroke(parent: &mut ChildSpawnerCommands, color: Color, width: f32, points: &[(f32, f32)]) {
    for pair in points.windows(2) {
        let a = Vec2::from(pair[0]);
        let b = Vec2::from(pair[1]);
        let center = (a + b) * 0.5;
        let length = a.distance(b) + 0.7;
        parent.spawn((
            rect(
                center.x - length * 0.5,
                center.y - width * 0.5,
                length,
                width,
            ),
            UiTransform::from_rotation(Rot2::radians((b - a).to_angle())),
            BackgroundColor(color),
        ));
    }
}

fn rounded(x: f32, y: f32, w: f32, h: f32, r: f32) -> Node {
    Node {
        border_radius: BorderRadius::all(px(r)),
        ..rect(x, y, w, h)
    }
}

pub(super) fn plan(panel: &mut ChildSpawnerCommands) {
    panel
        .spawn(rounded(100., 230., 100., 194., 14.))
        .with_children(|body| {
            body.spawn((
                rounded(11., 5., 78., 185., 12.),
                BackgroundColor(Color::srgb_u8(16, 20, 32)),
            ));
            for sign in [-1., 1.] {
                let line = |p: &mut ChildSpawnerCommands, color, points: &[(f32, f32)]| {
                    let half: Vec<_> = points.iter().map(|&(x, y)| (50. + sign * x, y)).collect();
                    stroke(p, color, 1.4, &half);
                };
                line(
                    body,
                    BODY,
                    &[
                        (0., 0.),
                        (32., 2.),
                        (42., 10.),
                        (45., 27.),
                        (44., 54.),
                        (39., 72.),
                        (39., 120.),
                        (45., 136.),
                        (46., 170.),
                        (41., 190.),
                        (0., 192.),
                    ],
                );
                line(
                    body,
                    SEAM,
                    &[
                        (0., 49.),
                        (24., 52.),
                        (31., 62.),
                        (27., 111.),
                        (20., 122.),
                        (0., 124.),
                    ],
                );
                line(
                    body,
                    SEAM,
                    &[(0., 135.), (26., 135.), (29., 175.), (0., 175.)],
                );
                line(body, REFERENCE, &[(19., 11.), (34., 14.), (36., 19.)]);
                line(body, SEAM, &[(13., 19.), (17., 40.)]);
                line(body, SEAM, &[(34., 74.), (34., 111.)]);
                line(body, super::RED, &[(24., 184.), (37., 182.)]);
            }
            body.spawn((rounded(25., 55., 50., 19., 5.), BackgroundColor(GLASS)));
            body.spawn((rounded(30., 110., 40., 9., 3.), BackgroundColor(GLASS)));
            for x in [34., 42., 50., 58., 66.] {
                body.spawn((rect(x, 141., 1., 28.), BackgroundColor(TRACK)));
            }
            stroke(body, REFERENCE, 2., &[(44., 94.), (50., 88.), (56., 94.)]);
            for i in 0..4 {
                let x = if i % 2 == 0 { 4. } else { 96. };
                let y = if i < 2 { 38. } else { 154. };
                body.spawn((
                    MovingPart::Wheel(i),
                    Node {
                        border: UiRect::all(px(1.5)),
                        ..rounded(x - 8., y - 19., 16., 38., 4.)
                    },
                    BorderColor::all(BODY),
                    BackgroundColor(TRACK),
                ))
                .with_children(|wheel| {
                    for y in [6., 13., 20., 27.] {
                        wheel.spawn((rect(2., y, 9., 1.), BackgroundColor(Color::BLACK)));
                    }
                });
            }
        });
}

pub(super) fn profile(panel: &mut ChildSpawnerCommands) {
    panel
        .spawn((MovingPart::Profile, rect(45., 526., 210., 84.)))
        .with_children(|p| {
            stroke(
                p,
                BODY,
                1.8,
                &[
                    (0., 52.),
                    (5., 38.),
                    (16., 31.),
                    (60., 29.),
                    (88., 6.),
                    (98., 3.),
                    (139., 3.),
                    (160., 25.),
                    (206., 29.),
                    (210., 49.),
                    (196., 55.),
                ],
            );
            stroke(
                p,
                BODY,
                1.8,
                &[
                    (0., 52.),
                    (13., 55.),
                    (18., 39.),
                    (28., 33.),
                    (45., 33.),
                    (56., 41.),
                    (61., 61.),
                    (145., 61.),
                    (150., 43.),
                    (160., 34.),
                    (178., 34.),
                    (189., 40.),
                    (196., 55.),
                ],
            );
            stroke(
                p,
                SEAM,
                1.4,
                &[
                    (68., 29.),
                    (94., 9.),
                    (132., 9.),
                    (146., 28.),
                    (68., 29.),
                    (72., 55.),
                    (137., 55.),
                    (146., 28.),
                ],
            );
            stroke(p, SEAM, 2., &[(116., 10.), (116., 28.)]);
            stroke(p, REFERENCE, 2., &[(8., 38.), (17., 35.)]);
            stroke(p, super::RED, 2., &[(203., 33.), (205., 42.)]);
            for x in [36., 170.] {
                for (r, c) in [(20., BODY), (18., TRACK), (10., SEAM), (6., Color::BLACK)] {
                    p.spawn((
                        rounded(x - r, 59. - r, 2. * r, 2. * r, r),
                        BackgroundColor(c),
                    ));
                }
            }
        });
    panel
        .spawn((MovingPart::Arrow, rect(140., 479., 20., 40.)))
        .with_children(|arrow| {
            stroke(arrow, REFERENCE, 3., &[(10., 0.), (10., 38.)]);
            stroke(arrow, REFERENCE, 3., &[(1., 29.), (10., 38.), (19., 29.)]);
        });
}
