//! Fixed columns for live IEC byte counts and throughputs.
use cu29::units::si::{f64::Information, information::*};

fn scaled(bytes: Option<f64>, rate: bool) -> String {
    let width = if rate { 5 } else { 3 };
    let Some(bytes) = bytes.filter(|n| n.is_finite() && *n >= 0.0) else {
        return format!("{:>7} {:width$}", "n/a", "");
    };
    let scale = [
        (Information::new::<exbibyte>(1.0), "EiB"),
        (Information::new::<pebibyte>(1.0), "PiB"),
        (Information::new::<tebibyte>(1.0), "TiB"),
        (Information::new::<gibibyte>(1.0), "GiB"),
        (Information::new::<mebibyte>(1.0), "MiB"),
        (Information::new::<kibibyte>(1.0), "KiB"),
    ];
    let (n, unit) = scale
        .iter()
        .find_map(|(scale, unit)| {
            let divisor = scale.get::<byte>();
            (bytes >= divisor).then_some((bytes / divisor, *unit))
        })
        .unwrap_or((bytes, "B"));
    format!(
        "{n:7.2} {unit}{}{}",
        if rate { "/s" } else { "" },
        if unit == "B" { "  " } else { "" }
    )
}

pub(crate) fn size(bytes: Option<f64>) -> String {
    scaled(bytes, false)
}
pub(crate) fn rate(bytes_per_second: Option<f64>) -> String {
    scaled(bytes_per_second, true)
}

#[test]
fn byte_columns_hold_through_iec_prefix_changes() {
    for (n, unit) in [
        (0., "B/s"),
        (1023., "B/s"),
        (1024., "KiB/s"),
        (1048576., "MiB/s"),
        (1073741824., "GiB/s"),
        (1099511627776., "TiB/s"),
    ] {
        let s = rate(Some(n));
        assert_eq!(s.len(), rate(None).len());
        assert_eq!(s[8..].trim_end(), unit);
        assert_eq!(size(Some(n)).len(), size(None).len());
    }
    assert_eq!(rate(Some(1073741824.)).trim(), "1.00 GiB/s");
}
