//! The writer's side of a lane: one unbound Unix datagram socket sending
//! [`Command`]s to a provider's endpoint.
//!
//! A writer obtains a [`Ticket`] from the daemon's grant
//! (`POST /v1/end_effectors/{side}/lane` answers `generation`, `lane_token`
//! and `endpoint`), opens a [`LaneSender`] on the endpoint, and calls
//! [`LaneSender::send`] for every new set of targets and
//! [`LaneSender::keep_alive`] whenever it has nothing new to say within its
//! keep-alive. The sender stamps the contract's fields (instance, seq,
//! `mono_ns`, a strictly increasing `timestamp_us`); it decides nothing: the
//! provider judges every datagram and echoes its verdict.

use std::{
    io,
    os::unix::net::UnixDatagram,
    path::{Path, PathBuf},
};

use crate::{MAX_JOINTS, frame::Command, monotonic_ns, random_nonzero, wall_clock_us};

/// What a grant gives its holder to write the lane with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ticket {
    /// The grant generation.
    pub generation: u64,
    /// The grant's token.
    pub lane_token: u64,
    /// The keep-alive the writer promises, milliseconds: at most the offer's
    /// `max_keepalive_ms`.
    pub keepalive_ms: u32,
}

/// Why a command was not sent.
#[derive(Debug, thiserror::Error)]
pub enum SendError {
    /// More targets than a command carries, or none to repeat.
    #[error("{0}")]
    Invalid(String),
    /// The socket refused the datagram: no provider bound at the endpoint
    /// (`ECONNREFUSED`, `ENOENT`), no permission, or a full receive buffer
    /// (`EAGAIN`: the provider is not reading).
    #[error("send to the lane endpoint: {0}")]
    Io(#[from] io::Error),
}

/// A lane writer.
#[derive(Debug)]
pub struct LaneSender {
    socket: UnixDatagram,
    endpoint: PathBuf,
    instance_id: u64,
    seq: u64,
    last_timestamp_us: u64,
    last: Option<(Ticket, Vec<f64>)>,
}

impl LaneSender {
    /// A sender to the provider's socket at `endpoint`.
    ///
    /// # Errors
    ///
    /// When the socket cannot be created.
    pub fn new(endpoint: impl AsRef<Path>) -> io::Result<Self> {
        let socket = UnixDatagram::unbound()?;
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            endpoint: endpoint.as_ref().to_path_buf(),
            instance_id: random_nonzero(),
            seq: 0,
            last_timestamp_us: 0,
            last: None,
        })
    }

    /// The endpoint this sender writes to.
    #[must_use]
    pub fn endpoint(&self) -> &Path {
        &self.endpoint
    }

    /// This writer's instance id, as every command it sends carries it.
    #[must_use]
    pub const fn instance_id(&self) -> u64 {
        self.instance_id
    }

    /// Send `targets` under `ticket`, stamped now.
    ///
    /// # Errors
    ///
    /// [`SendError::Invalid`] for more than [`MAX_JOINTS`] targets;
    /// [`SendError::Io`] when the socket refuses the datagram.
    pub fn send(&mut self, ticket: &Ticket, targets: &[f64]) -> Result<Command, SendError> {
        if targets.len() > MAX_JOINTS {
            return Err(SendError::Invalid(format!(
                "{} targets: a command carries at most {MAX_JOINTS}",
                targets.len()
            )));
        }
        let command = self.stamp(ticket, targets);
        self.socket.send_to(&command.encode(), &self.endpoint)?;
        self.last = Some((*ticket, targets.to_vec()));
        Ok(command)
    }

    /// Send the newest targets again, newly stamped: the keep-alive of a
    /// writer whose targets have not changed.
    ///
    /// # Errors
    ///
    /// [`SendError::Invalid`] before anything was sent; otherwise as
    /// [`Self::send`].
    pub fn keep_alive(&mut self) -> Result<Command, SendError> {
        let Some((ticket, targets)) = self.last.clone() else {
            return Err(SendError::Invalid(
                "nothing was sent yet, so there is nothing to keep alive".to_owned(),
            ));
        };
        self.send(&ticket, &targets)
    }

    /// Send a command the caller built itself, as is: for tests of a
    /// provider's refusals.
    ///
    /// # Errors
    ///
    /// When the socket refuses the datagram.
    pub fn send_raw(&self, bytes: &[u8]) -> io::Result<()> {
        self.socket.send_to(bytes, &self.endpoint).map(|_| ())
    }

    /// The command [`Self::send`] would send for `targets` now, with the
    /// sender's seq and timestamp advanced.
    ///
    /// # Panics
    ///
    /// For more than [`MAX_JOINTS`] targets.
    pub fn stamp(&mut self, ticket: &Ticket, targets: &[f64]) -> Command {
        self.seq += 1;
        self.last_timestamp_us = wall_clock_us().max(self.last_timestamp_us + 1);
        Command::joints(
            self.instance_id,
            self.seq,
            monotonic_ns(),
            ticket.generation,
            ticket.lane_token,
            self.last_timestamp_us,
            ticket.keepalive_ms,
            targets,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sender_stamps_increasing_fields_and_reaches_a_bound_socket() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("a.sock");
        let receiver = UnixDatagram::bind(&path).unwrap();
        let mut sender = LaneSender::new(&path).unwrap();
        let ticket = Ticket {
            generation: 3,
            lane_token: 0xbeef,
            keepalive_ms: 200,
        };
        let first = sender.send(&ticket, &[0.1, 0.2]).unwrap();
        let second = sender.keep_alive().unwrap();
        assert_eq!(second.seq, first.seq + 1);
        assert!(second.timestamp_us > first.timestamp_us);
        assert!(second.mono_ns >= first.mono_ns);
        let mut buffer = [0_u8; 512];
        let length = receiver.recv(&mut buffer).unwrap();
        assert_eq!(Command::decode(&buffer[..length]).unwrap(), first);
        let length = receiver.recv(&mut buffer).unwrap();
        let received = Command::decode(&buffer[..length]).unwrap();
        assert_eq!(received.targets(), &[0.1, 0.2]);
        assert_eq!(received.generation, 3);
        assert_eq!(received.lane_token, 0xbeef);
    }

    #[test]
    fn nothing_bound_is_an_error_not_a_silent_loss() {
        let dir = tempfile::tempdir().unwrap();
        let mut sender = LaneSender::new(dir.path().join("none.sock")).unwrap();
        let ticket = Ticket {
            generation: 1,
            lane_token: 1,
            keepalive_ms: 200,
        };
        assert!(matches!(
            sender.send(&ticket, &[0.0]),
            Err(SendError::Io(_))
        ));
        assert!(matches!(
            LaneSender::new(dir.path().join("x")).unwrap().keep_alive(),
            Err(SendError::Invalid(_))
        ));
    }
}
