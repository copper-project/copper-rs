//! Host-only sensor types for Copper's generated graph. The simulation
//! callback supplies the samples. Keep output order aligned with the drivers.
use cu_gnss_payloads::{
    GnssAccuracy, GnssCommandAck, GnssEpochTime, GnssFixSolution, GnssInfoText, GnssRawUbxFrame,
    GnssRfStatus, GnssSatelliteState, GnssSatsInView, GnssSignalState,
};
use cu29::prelude::*;
use cu29::simulation::{CuSimSrcTask, CuSimSrcTaskPack};
pub type Bmi088Source = CuSimSrcTask<fc::ImuPayload>;
pub type Dps310Source = CuSimSrcTask<cu_sensor_payloads::BarometerPayload>;
pub type Ist8310Source = CuSimSrcTask<cu_sensor_payloads::MagnetometerPayload>;
pub type GnssSource = CuSimSrcTaskPack<
    output_msg!(
        GnssEpochTime,
        GnssFixSolution,
        GnssAccuracy,
        GnssSatsInView,
        GnssSatelliteState,
        GnssSignalState,
        GnssRfStatus,
        GnssInfoText,
        GnssCommandAck,
        GnssRawUbxFrame
    ),
>;

pub type Control = CuSimSrcTask<crate::planning::Control>;
