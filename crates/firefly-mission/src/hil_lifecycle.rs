//! Proof that a board daemon started under the simulation-only HIL profile.

use std::{
    fs, io,
    path::Path,
    time::{SystemTime, UNIX_EPOCH},
};

pub const BOARD_ROOT: &str = "/opt/firefly";
pub const BOARD_STATE: &str = "/run";
const SESSION: &str = "firefly-hil-session";
const STOP: &str = "firefly-hil-stop";
const PROFILE: &[u8] = include_bytes!("../../../configs/processes-hil.toml");

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Session(u128);

impl Session {
    /// Publish the identity after the previous stack has stopped and before HIL starts.
    ///
    /// # Errors
    /// Returns an error for a non-HIL profile, an unreadable clock, or marker I/O failure.
    pub fn begin(root: &Path, state: &Path) -> io::Result<Self> {
        if fs::read(root.join("configs/processes.toml"))? != PROFILE {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "expected the shipped simulation-only HIL process profile",
            ));
        }
        Self::clear(state)?;
        let session = Self(
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_err(io::Error::other)?
                .as_nanos(),
        );
        fs::write(state.join(SESSION), session.0.to_string())?;
        Ok(session)
    }

    /// Read a boot-scoped identity only while the complete HIL profile is selected.
    #[must_use]
    pub fn current(root: &Path, state: &Path) -> Option<Self> {
        let session = read_identity(state, SESSION)?;
        (fs::read(root.join("configs/processes.toml"))
            .ok()?
            .as_slice()
            == PROFILE)
            .then_some(session)
    }

    /// The transition lock serializes the watchdog request with HIL startup.
    ///
    /// # Errors
    /// Returns an error if the stop marker cannot be written.
    pub fn request_stop(self, state: &Path) -> io::Result<()> {
        fs::write(state.join(STOP), self.0.to_string())
    }

    #[must_use]
    pub fn stop_requested(self, root: &Path, state: &Path) -> bool {
        read_identity(state, STOP) == Some(self) && Self::current(root, state) == Some(self)
    }

    /// Remove both boot-scoped markers before bringing the normal profile up.
    ///
    /// # Errors
    /// Returns any I/O failure other than an absent marker.
    pub fn clear(state: &Path) -> io::Result<()> {
        for name in [STOP, SESSION] {
            match fs::remove_file(state.join(name)) {
                Ok(()) => (),
                Err(error) if error.kind() == io::ErrorKind::NotFound => (),
                Err(error) => return Err(error),
            }
        }
        Ok(())
    }
}

fn read_identity(state: &Path, name: &str) -> Option<Session> {
    let value = fs::read_to_string(state.join(name)).ok()?.parse().ok()?;
    (value > 0).then_some(Session(value))
}
