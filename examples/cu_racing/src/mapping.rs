//! Dead reckoning, scan matching and track construction in the survey frame.
pub mod localization;
pub mod track_builder;
pub(crate) type Road = std::sync::Arc<Vec<crate::track::Section>>;
