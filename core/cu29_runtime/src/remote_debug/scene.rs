//! Application-authored geometry for a distributed replay frontier.
use super::RrdPayload;
use super::distributed::{SystemSnapshot, SystemView};
use crate::distributed_replay::{DistributedDebugSession, Participant};
use cu_rerun::rerun::{AsComponents, EntityPath, RecordingStream};
use cu29_traits::{CuError, CuResult};
use std::collections::BTreeMap;

/// Copper scopes every entity to the view and resolves ownership from the recording.
pub struct SystemScene<'a> {
    session: &'a DistributedDebugSession,
    rec: &'a RecordingStream,
    root: EntityPath,
    picks: &'a mut BTreeMap<String, Participant>,
}

/// An instance selected by the backend from a registered subsystem.
pub struct SceneInstance<'a, 'b> {
    scene: &'a mut SystemScene<'b>,
    owner: &'a Participant,
}

impl SystemView {
    /// Use the view identifier as the root for a spatial scene.
    pub fn spatial_3d(id: &str, label: &str) -> Self {
        Self {
            id: id.into(),
            label: label.into(),
            root: EntityPath::from_single_string(id).to_string(),
            view_class: "3D".into(),
        }
    }

    pub(super) fn render(
        &self,
        session: &DistributedDebugSession,
        draw: super::distributed::Render,
    ) -> CuResult<SystemSnapshot> {
        let revision = session
            .frontier()
            .ok_or(CuError::from("Seek before rendering"))?
            .revision;
        let mut picks = BTreeMap::new();
        let bytes = cu_rerun::system_rrd(revision, |rec| {
            draw(&mut SystemScene {
                session,
                rec,
                root: EntityPath::from(self.root.as_str()),
                picks: &mut picks,
            })
        })?;
        Ok(SystemSnapshot {
            rrd: RrdPayload {
                bytes,
                composition: None,
            },
            picks,
        })
    }
}

impl SystemScene<'_> {
    /// Log shared geometry or coordinate conventions. Empty name means the view root.
    pub fn log(&self, name: &str, data: &impl AsComponents) -> CuResult<()> {
        let path = if name.is_empty() {
            self.root.clone()
        } else {
            self.root.join(&EntityPath::from_single_string(name))
        };
        self.rec
            .log(path, data)
            .map_err(|e| CuError::new_with_cause("system geometry", e))
    }

    /// Draw one component belonging to a singleton subsystem.
    pub fn part(&mut self, subsystem: &str, name: &str, data: &impl AsComponents) -> CuResult<()> {
        let mut matching = self
            .session
            .participants()
            .map(|(p, _)| p)
            .filter(|p| p.subsystem_id == subsystem);
        let owner = matching
            .next()
            .ok_or_else(|| CuError::from(format!("No recording for {subsystem}")))?;
        if matching.next().is_some() {
            return Err(format!("Use each for repeated subsystem {subsystem}").into());
        }
        SceneInstance { scene: self, owner }.log(name, data)
    }

    /// Draw zero or more named parts for each recorded instance.
    pub fn each(
        &mut self,
        subsystem: &str,
        mut draw: impl FnMut(&mut SceneInstance<'_, '_>) -> CuResult<()>,
    ) -> CuResult<()> {
        for (owner, _) in self
            .session
            .participants()
            .filter(|(p, _)| p.subsystem_id == subsystem)
        {
            draw(&mut SceneInstance { scene: self, owner })?;
        }
        Ok(())
    }
}

impl SceneInstance<'_, '_> {
    /// Recorded instance ID within the subsystem selected by [`SystemScene::each`].
    pub fn instance_id(&self) -> u32 {
        self.owner.instance_id
    }

    /// Read the latest projected value valid at this instance's causal cursor.
    pub fn latest<T: 'static>(&self, max_age_ns: u64) -> Option<&T> {
        self.scene.session.latest_projected(self.owner, max_age_ns)
    }
    /// Draw a selectable entity. Copper namespaces it and records the pick target.
    pub fn log(&mut self, name: &str, data: &impl AsComponents) -> CuResult<()> {
        let path = self
            .scene
            .root
            .join(&EntityPath::from_single_string(&self.owner.subsystem_id))
            .join(&EntityPath::from_single_string(
                self.owner.instance_id.to_string(),
            ))
            .join(&EntityPath::from_single_string(name));
        self.scene
            .rec
            .log(path.clone(), data)
            .map_err(|e| CuError::new_with_cause("system part", e))?;
        self.scene
            .picks
            .insert(path.to_string(), self.owner.clone());
        Ok(())
    }
}
