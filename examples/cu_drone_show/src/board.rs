//! Board bindings for one drone. The host intercepts I/O through SimStep.
extern crate alloc;

use crate::flight::Light;
use alloc::sync::Arc;
use core::sync::atomic::{AtomicBool, Ordering};
use cu29::prelude::*;

#[cfg(target_os = "none")]
mod sources {
    pub type Bmi088Source = cu_bmi088::Bmi088Source<
        cu_micoairh743::Bmi088Spi,
        cu_micoairh743::Bmi088AccCs,
        cu_micoairh743::Bmi088GyrCs,
        cu_micoairh743::Bmi088Delay,
    >;
    pub type Dps310Source = cu_dps310::Dps310Source<cu_micoairh743::Dps310I2c>;
    pub type Ist8310Source = cu_ist8310::Ist8310Source<cu_micoairh743::Ist8310I2c>;
    pub type GnssSource = cu_gnss_ublox::UbxSourceTask<cu_micoairh743::Uart3Port>;
}

#[cfg(not(target_os = "none"))]
pub use crate::sim::sources::*;
#[cfg(target_os = "none")]
pub use sources::*;

/// RGB output placeholder until the show has a physical lamp driver.
/// The simulator intercepts the full linear RGB command before this sink.
#[derive(Reflect)]
pub struct RgbLamp;

impl Freezable for RgbLamp {}

impl CuSinkTask for RgbLamp {
    type Resources<'r> = ();
    type Input<'m> = CuMsg<Light>;

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(&mut self, _: &CuContext, _: &Self::Input<'_>) -> CuResult<()> {
        Ok(())
    }
}

/// Resources owned by a single drone instance.
pub struct DroneResources;
bundle_resources!(DroneResources: Armed);

impl ResourceBundle for DroneResources {
    fn build(
        bundle: BundleContext<Self>,
        _: Option<&ComponentConfig>,
        manager: &mut ResourceManager,
    ) -> CuResult<()> {
        manager.add_shared(
            bundle.key(DroneResourcesId::Armed),
            Arc::new(AtomicBool::new(false)),
        )
    }
}

mod arming_resources {
    use super::*;
    cu29::resources!({armed => Shared<AtomicBool>});
}

/// The local supervisor must renew permission every tick. Peer assignments
/// cannot arm the drone.
#[derive(Reflect)]
#[reflect(from_reflect = false)]
pub struct ArmingSource {
    #[reflect(ignore)]
    armed: Arc<AtomicBool>,
}

impl Freezable for ArmingSource {}
impl CuSrcTask for ArmingSource {
    type Output<'m> = CuMsg<bool>;
    type Resources<'r> = arming_resources::Resources;

    fn new(_: Option<&ComponentConfig>, resources: Self::Resources<'_>) -> CuResult<Self> {
        Ok(Self {
            armed: resources.armed,
        })
    }

    fn process(&mut self, ctx: &CuContext, out: &mut Self::Output<'_>) -> CuResult<()> {
        out.set_payload(self.armed.swap(false, Ordering::Relaxed));
        out.tov = Tov::Time(ctx.now());
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn local_resources() -> ResourceManager {
        let mut manager = ResourceManager::new(&[1]);
        let bundle =
            BundleContext::<DroneResources>::new(cu29::resource::BundleIndex::new(0), "local");
        DroneResources::build(bundle, None, &mut manager).unwrap();
        manager
    }

    #[test]
    fn arming_requires_a_fresh_local_decision() {
        let manager = local_resources();
        let key = cu29::resource::BundleIndex::new(0).key::<AtomicBool, _>(DroneResourcesId::Armed);
        let armed = manager.borrow_shared_arc(key).unwrap();
        let mut source = ArmingSource::new(
            None,
            arming_resources::Resources {
                armed: armed.clone(),
            },
        )
        .unwrap();
        let ctx = CuContext::new_with_clock();
        let mut output = CuMsg::default();
        for (renew, expected) in [(false, false), (true, true), (false, false)] {
            if renew {
                armed.store(true, Ordering::Relaxed);
            }
            source.process(&ctx, &mut output).unwrap();
            assert_eq!(output.payload(), Some(&expected));
        }
    }
}
