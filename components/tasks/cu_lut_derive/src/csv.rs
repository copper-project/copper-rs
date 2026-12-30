//! Host-side implementation of cu_lut::csv!.
//! Only the encoded byte literal crosses the host/target boundary.

use proc_macro::{Literal, TokenStream};
use std::{collections::HashSet, path::PathBuf};
use syn::{
    Ident, LitInt, LitStr, Token, bracketed,
    parse::{Parse, ParseStream},
    parse_macro_input,
};

use cu29_units::constant::{self, Quantity, Unit};

#[derive(Clone, Copy)]
struct Source {
    quantity: Quantity,
    unit: Unit,
}

impl Parse for Source {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        let name = input.parse::<Ident>()?;
        let definition = constant::DEFINITIONS
            .iter()
            .find(|d| name == d.quantity.type_name())
            .ok_or_else(|| syn::Error::new(name.span(), "expected a supported Copper quantity"))?;
        let unit = if input.peek(syn::token::Paren) {
            let args;
            syn::parenthesized!(args in input);
            let unit = args.parse::<Ident>()?;
            if !args.is_empty() {
                return Err(args.error("expected one unit"));
            }
            Unit::from_name(&unit.to_string())
                .filter(|u| definition.compatible_units.contains(&u.name()))
                .ok_or_else(|| {
                    syn::Error::new(
                        unit.span(),
                        format!(
                            "expected {name} in {}",
                            definition.compatible_units.join(", ")
                        ),
                    )
                })?
        } else if name == "Ratio" {
            Unit::ratio
        } else {
            return Err(syn::Error::new(
                name.span(),
                format!(
                    "specify the CSV unit, e.g. {name}({})",
                    definition.coherent_unit
                ),
            ));
        };
        Ok(Self {
            quantity: definition.quantity,
            unit,
        })
    }
}

fn schema(input: ParseStream, max: usize) -> syn::Result<Vec<Source>> {
    let list;
    if input.peek(syn::token::Bracket) {
        bracketed!(list in input);
        let source = list.parse::<Source>()?;
        list.parse::<Token![;]>()?;
        let count = list.parse::<LitInt>()?.base10_parse()?;
        if !list.is_empty() || !(1..=max).contains(&count) {
            return Err(list.error(format!("expected 1–{max} columns")));
        }
        Ok(vec![source; count])
    } else {
        syn::parenthesized!(list in input);
        let row = list.parse_terminated(Source::parse, Token![,])?;
        if !(1..=max.min(16)).contains(&row.len()) {
            return Err(list.error(format!("expected 1–{} tuple fields", max.min(16))));
        }
        Ok(row.into_iter().collect())
    }
}

struct Spec {
    axes: Vec<Source>,
    channels: Vec<Source>,
    file: LitStr,
    coordinate: String,
    value: String,
    inputs: Vec<String>,
    outputs: Vec<String>,
    matrix: bool,
}

fn columns(input: ParseStream, count: usize) -> syn::Result<Vec<String>> {
    let list;
    bracketed!(list in input);
    let names = list.parse_terminated(|p| p.parse::<LitStr>().map(|s| s.value()), Token![,])?;
    if names.len() != count {
        return Err(list.error(format!(
            "expected {count} column names, got {}",
            names.len()
        )));
    }
    Ok(names.into_iter().collect())
}

impl Parse for Spec {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        let file = input.parse()?;
        let coordinate = input.parse::<Ident>()?.to_string();
        let value = input.parse::<Ident>()?.to_string();
        let axes = schema(input, 8)?;
        let channels = schema(input, 255)?;
        let (d, c) = (axes.len(), channels.len());
        let mode = input.parse::<Ident>()?;
        if mode != "matrix" && mode != "inputs" {
            return Err(syn::Error::new(mode.span(), "expected inputs or matrix"));
        }
        let matrix = mode == "matrix";
        if matrix && (d, c) != (2, 1) {
            return Err(input.error("a matrix requires two inputs and one output"));
        }
        let inputs = columns(input, d)?;
        let outputs = columns(input, c)?;
        let mut names = HashSet::new();
        for name in inputs.iter().chain(&outputs) {
            if name.trim().is_empty() || !names.insert(name) {
                return Err(input.error(format!("empty or repeated column name {name:?}")));
            }
        }
        Ok(Self {
            axes,
            channels,
            file,
            coordinate,
            value,
            inputs,
            outputs,
            matrix,
        })
    }
}

/// Expand the normalized arguments from the public declarative macro.
pub(super) fn encode(input: TokenStream) -> TokenStream {
    let spec = parse_macro_input!(input as Spec);
    let file = spec.file.value();
    let path = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap()).join(&file);
    match std::fs::read(path)
        .map_err(|e| e.to_string())
        .and_then(|data| spec.compile(&data))
    {
        Ok(bytes) => proc_macro::TokenTree::Literal(Literal::byte_string(&bytes)).into(),
        Err(e) => syn::Error::new(spec.file.span(), format!("{file}: {e}"))
            .to_compile_error()
            .into(),
    }
}

struct Sample {
    point: Vec<f64>,
    values: Vec<u8>,
    record: usize,
}

fn number(
    text: &str,
    source: Source,
    kind: &str,
    record: usize,
    name: &str,
) -> Result<f64, String> {
    let value = match kind {
        "f32" => text
            .parse::<f32>()
            .ok()
            .and_then(|x| constant::normalize_f32(source.quantity, source.unit, x))
            .map(f64::from),
        "f64" => text
            .parse::<f64>()
            .ok()
            .and_then(|x| constant::normalize_f64(source.quantity, source.unit, x)),
        _ => return Err(format!("expected f32 or f64, got {kind}")),
    };
    value.filter(|v| v.is_finite()).ok_or_else(|| {
        format!("record {record}, column {name:?}: expected a finite {kind}, got {text:?}")
    })
}

fn write_float(bytes: &mut Vec<u8>, kind: &str, value: f64) {
    if kind == "f32" {
        bytes.extend((value as f32).to_le_bytes());
    } else {
        bytes.extend(value.to_le_bytes());
    }
}

impl Spec {
    fn compile(&self, data: &[u8]) -> Result<Vec<u8>, String> {
        let mut reader = csv::ReaderBuilder::new()
            .trim(csv::Trim::All)
            .from_reader(data);
        let header = reader.headers().map_err(|e| e.to_string())?.clone();
        let mut seen = HashSet::new();
        for name in &header {
            if name.is_empty() || !seen.insert(name) {
                return Err(format!("empty or duplicate header {name:?}"));
            }
        }
        let mut samples = Vec::new();
        if self.matrix {
            let corner = format!("{}/{}:{}", self.inputs[0], self.inputs[1], self.outputs[0]);
            if header.get(0) != Some(&corner) {
                return Err(format!("expected {corner:?} in the top left cell"));
            }
            let xs = header
                .iter()
                .skip(1)
                .map(|x| number(x, self.axes[1], &self.coordinate, 1, &self.inputs[1]))
                .collect::<Result<Vec<_>, _>>()?;
            for (i, row) in reader.records().enumerate() {
                let row = row.map_err(|e| e.to_string())?;
                let y = number(
                    &row[0],
                    self.axes[0],
                    &self.coordinate,
                    i + 2,
                    &self.inputs[0],
                )?;
                for (j, &x) in xs.iter().enumerate() {
                    let mut values = Vec::new();
                    write_float(
                        &mut values,
                        &self.value,
                        number(
                            &row[j + 1],
                            self.channels[0],
                            &self.value,
                            i + 2,
                            &header[j + 1],
                        )?,
                    );
                    samples.push(Sample {
                        point: vec![y, x],
                        values,
                        record: i + 2,
                    });
                }
            }
        } else {
            let index = |name: &String| {
                header
                    .iter()
                    .position(|s| s == name)
                    .ok_or_else(|| format!("missing column {name:?}, found {header:?}"))
            };
            let inputs = self
                .inputs
                .iter()
                .map(index)
                .collect::<Result<Vec<_>, _>>()?;
            let outputs = self
                .outputs
                .iter()
                .map(index)
                .collect::<Result<Vec<_>, _>>()?;
            for (i, row) in reader.records().enumerate() {
                let row = row.map_err(|e| e.to_string())?;
                let point = inputs
                    .iter()
                    .zip(&self.axes)
                    .map(|(&j, &unit)| number(&row[j], unit, &self.coordinate, i + 2, &header[j]))
                    .collect::<Result<_, _>>()?;
                let mut values = Vec::new();
                for (&j, &unit) in outputs.iter().zip(&self.channels) {
                    write_float(
                        &mut values,
                        &self.value,
                        number(&row[j], unit, &self.value, i + 2, &header[j])?,
                    );
                }
                samples.push(Sample {
                    point,
                    values,
                    record: i + 2,
                });
            }
        }
        self.grid(samples)
    }

    fn describe(&self, point: &[f64]) -> String {
        self.inputs
            .iter()
            .zip(point)
            .map(|(name, x)| {
                if self.coordinate == "f32" {
                    format!("{name}={}", *x as f32)
                } else {
                    format!("{name}={x}")
                }
            })
            .collect::<Vec<_>>()
            .join(", ")
    }

    fn grid(&self, mut samples: Vec<Sample>) -> Result<Vec<u8>, String> {
        // Finite coordinates compare numerically, including signed zero.
        samples.sort_by(|a, b| a.point.partial_cmp(&b.point).unwrap());
        for pair in samples.windows(2) {
            if pair[0].point == pair[1].point {
                return Err(format!(
                    "duplicate point at {} (records {} and {})",
                    self.describe(&pair[0].point),
                    pair[0].record,
                    pair[1].record
                ));
            }
        }
        // CULUT v2, explicit knots, interleaved channels, last axis fastest.
        let tag = |kind: &str| if kind == "f32" { 1 } else { 2 };
        let d = self.inputs.len() as u8;
        let mut bytes = b"CULUT\x03".to_vec();
        bytes.extend([d, self.outputs.len() as u8]);
        for col in self.axes.iter().chain(&self.channels) {
            bytes.extend(col.quantity.id().to_le_bytes());
            bytes.extend(0_u32.to_le_bytes());
        }
        bytes.extend(b"CULUT\x02");
        bytes.extend([
            d,
            self.outputs.len() as u8,
            tag(&self.coordinate),
            tag(&self.value),
            0,
        ]);
        bytes.extend((0..d).rev());
        let mut axes = Vec::new();
        for (i, name) in self.inputs.iter().enumerate() {
            let mut axis: Vec<_> = samples.iter().map(|s| s.point[i]).collect();
            axis.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
            axis.dedup();
            if axis.len() < 2 {
                return Err(format!(
                    "axis {name:?} needs at least two distinct coordinates"
                ));
            }
            bytes.extend(
                u32::try_from(axis.len())
                    .map_err(|_| "axis too large")?
                    .to_le_bytes(),
            );
            bytes.push(1);
            for &x in &axis {
                write_float(&mut bytes, &self.coordinate, x);
            }
            axes.push(axis);
        }
        // Walk only the supplied rows plus the first hole, even for sparse exports.
        let mut expected = vec![0.; axes.len()];
        for n in 0..=samples.len() {
            let mut index = n;
            for (x, axis) in expected.iter_mut().zip(&axes).rev() {
                *x = axis[index % axis.len()];
                index /= axis.len();
            }
            if index != 0 {
                break;
            }
            let Some(sample) = samples.get(n).filter(|s| s.point == expected) else {
                return Err(format!("missing point at {}", self.describe(&expected)));
            };
            bytes.extend(&sample.values);
        }
        Ok(bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_units_before_reading_data() {
        for bad in [
            "Angle",
            "Angle(newton)",
            "Mass(degree)",
            "Ratio(unknown)",
            "f32",
        ] {
            assert!(syn::parse_str::<Source>(bad).is_err(), "{bad}");
        }
        let percent = syn::parse_str::<Source>("Ratio(percent)").unwrap();
        assert_eq!(number("25", percent, "f32", 2, "duty").unwrap(), 0.25);
        let force = syn::parse_str::<Source>("Force(kilonewton)").unwrap();
        assert_eq!(number("2", force, "f64", 2, "thrust").unwrap(), 2000.);
        assert!(number("1e38", force, "f32", 2, "thrust").is_err());
    }

    fn compile(text: &str) -> Result<Vec<u8>, String> {
        syn::parse_str::<Spec>(r#""map.csv" f32 f32 [Ratio;2] [Ratio;1] inputs ["x","y"] ["z"]"#)
            .unwrap()
            .compile(text.as_bytes())
    }

    #[test]
    fn reordered_export_and_matrix_encode_identically() {
        let table = compile(
            "\u{feff}z,y, x ,note\r\n4,20,1,ok\r\n1,10,0,\"a,b\"\r\n2,20,0,ok\r\n3e0,10,1,ok",
        )
        .unwrap();
        let matrix = syn::parse_str::<Spec>(
            r#""map.csv" f32 f32 [Ratio;2] [Ratio;1] matrix ["x","y"] ["z"]"#,
        )
        .unwrap();
        assert_eq!(matrix.compile(b"x/y:z,20,10\n1,4,3\n0,2,1").unwrap(), table);
        assert!(
            matrix
                .compile(b"y/x:z,20,10\n1,4,3\n0,2,1")
                .unwrap_err()
                .contains("x/y:z")
        );
    }

    #[test]
    fn reports_the_faulty_record_or_missing_coordinates() {
        for (text, expected) in [
            ("x,y,z\n0,1,2\n1,1,2\n1,2,3", "missing point at x=0, y=2"),
            ("x,y,z\n0,1,2\n1,1,2\n0,2,3", "missing point at x=1, y=2"),
            ("x,y,z\n0,1,2\n-0,1,3", "records 2 and 3"),
            ("x,y,z\n0,1,2\n0,2,3", "axis \"x\""),
            ("x,y,z\n0,1,NaN", "record 2, column \"z\""),
            ("x,y,z\n0,1,", "record 2, column \"z\""),
            ("x,y,z\n0,1e50,2", "record 2, column \"y\""),
            ("x,y,z,z", "duplicate header"),
            ("x,y,a", "missing column"),
            ("x,y,z\n0,1", "fields"),
        ] {
            let error = compile(text).unwrap_err();
            assert!(error.contains(expected), "{error}");
        }
    }
}
