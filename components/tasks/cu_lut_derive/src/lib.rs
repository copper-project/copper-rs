//! Host-side procedural macros for `cu-lut`. Use the public macros in `cu_lut`.

#[cfg(feature = "csv")]
mod csv;

/// Encode CSV data as a lookup table for `cu_lut::csv!`.
#[cfg(feature = "csv")]
#[proc_macro]
pub fn encode_csv(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    csv::encode(input)
}
