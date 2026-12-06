//! The provider's side of a lane: the bound, non-blocking Unix datagram
//! socket every command arrives on.

use std::{
    io,
    os::unix::{fs::PermissionsExt, net::UnixDatagram},
    path::{Path, PathBuf},
};

use crate::{MAX_ENDPOINT_BYTES, frame::COMMAND_LEN};

/// The most datagrams [`Endpoint::drain`] reads at once. A provider's port
/// thread drains once per wake (every few milliseconds), so this is far
/// above any writer the gate would accept (a provider's ceiling is at most
/// a few hundred hertz), and a writer that floods the socket cannot keep
/// the thread from its stops, heartbeats and state: what is left waits for
/// the next wake, and the socket's own buffer drops the excess.
pub const MAX_DRAIN: usize = 64;

/// A bound lane socket. Dropping it removes the socket file.
#[derive(Debug)]
pub struct Endpoint {
    socket: UnixDatagram,
    path: PathBuf,
}

impl Endpoint {
    /// Bind `path` with `mode` (the contract's default is
    /// [`crate::DEFAULT_SOCKET_MODE`]), creating its directory when missing.
    /// A socket file left by an earlier process is removed first; any other
    /// kind of file at `path` is an error.
    ///
    /// # Errors
    ///
    /// A path longer than [`MAX_ENDPOINT_BYTES`] or not absolute
    /// (`InvalidInput`); a non-socket file at the path (`AlreadyExists`);
    /// whatever creating, binding or setting the mode fails with.
    pub fn bind(path: impl AsRef<Path>, mode: u32) -> io::Result<Self> {
        let path = path.as_ref();
        check_path(path)?;
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        match std::fs::symlink_metadata(path) {
            Ok(metadata) => {
                use std::os::unix::fs::FileTypeExt;
                if metadata.file_type().is_socket() {
                    std::fs::remove_file(path)?;
                } else {
                    return Err(io::Error::new(
                        io::ErrorKind::AlreadyExists,
                        format!("{} exists and is not a socket", path.display()),
                    ));
                }
            }
            Err(error) if error.kind() == io::ErrorKind::NotFound => {}
            Err(error) => return Err(error),
        }
        let socket = UnixDatagram::bind(path)?;
        socket.set_nonblocking(true)?;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(mode))?;
        Ok(Self {
            socket,
            path: path.to_path_buf(),
        })
    }

    /// The bound path.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// The datagrams waiting, oldest first, at most [`MAX_DRAIN`]; none when
    /// nothing waits. A datagram longer than a command is returned truncated
    /// to one byte more than a command, so the gate refuses it as malformed.
    ///
    /// # Errors
    ///
    /// A receive error other than `WouldBlock`.
    pub fn drain(&self) -> io::Result<Vec<Vec<u8>>> {
        self.drain_at_most(MAX_DRAIN)
    }

    fn drain_at_most(&self, most: usize) -> io::Result<Vec<Vec<u8>>> {
        let mut datagrams = Vec::new();
        let mut buffer = [0_u8; COMMAND_LEN + 1];
        while datagrams.len() < most {
            match self.socket.recv(&mut buffer) {
                Ok(length) => datagrams.push(buffer[..length].to_vec()),
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => return Ok(datagrams),
                Err(error) if error.kind() == io::ErrorKind::Interrupted => {}
                Err(error) => return Err(error),
            }
        }
        Ok(datagrams)
    }
}

impl Drop for Endpoint {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

/// Check that `path` can be an endpoint: absolute, UTF-8, 1 to
/// [`MAX_ENDPOINT_BYTES`] bytes.
///
/// # Errors
///
/// `InvalidInput` naming the defect.
pub fn check_path(path: &Path) -> io::Result<()> {
    let invalid = |message: String| Err(io::Error::new(io::ErrorKind::InvalidInput, message));
    let Some(text) = path.to_str() else {
        return invalid(format!("the endpoint {} is not UTF-8", path.display()));
    };
    if !path.is_absolute() {
        return invalid(format!("the endpoint {text} is not an absolute path"));
    }
    if text.len() > MAX_ENDPOINT_BYTES {
        return invalid(format!(
            "the endpoint {text} is {} bytes, more than {MAX_ENDPOINT_BYTES}",
            text.len()
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_endpoint_binds_with_its_mode_drains_and_removes_itself() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("lanes/a.sock");
        let endpoint = Endpoint::bind(&path, 0o660).unwrap();
        let mode = std::fs::metadata(&path).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o660);
        let sender = UnixDatagram::unbound().unwrap();
        sender.send_to(&[1, 2, 3], &path).unwrap();
        sender.send_to(&[0_u8; 400], &path).unwrap();
        let datagrams = endpoint.drain().unwrap();
        assert_eq!(datagrams.len(), 2);
        assert_eq!(datagrams[0], vec![1, 2, 3]);
        assert_eq!(datagrams[1].len(), COMMAND_LEN + 1);
        assert!(endpoint.drain().unwrap().is_empty());
        // A flood is read a bounded batch at a time, nothing lost in between
        // (a small batch: macOS queues few datagrams on a Unix socket).
        for index in 0..5_u8 {
            sender.send_to(&[index], &path).unwrap();
        }
        let first = endpoint.drain_at_most(3).unwrap();
        assert_eq!(first, [vec![0], vec![1], vec![2]]);
        assert_eq!(endpoint.drain().unwrap(), [vec![3], vec![4]]);
        // A second bind replaces a socket left behind.
        std::mem::forget(endpoint);
        let again = Endpoint::bind(&path, 0o600).unwrap();
        drop(again);
        assert!(!path.exists());
    }

    #[test]
    fn a_file_that_is_not_a_socket_is_not_replaced() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("a.sock");
        std::fs::write(&path, b"keep").unwrap();
        let error = Endpoint::bind(&path, 0o660).unwrap_err();
        assert_eq!(error.kind(), io::ErrorKind::AlreadyExists);
        assert_eq!(std::fs::read(&path).unwrap(), b"keep");
    }

    #[test]
    fn paths_are_checked() {
        assert!(check_path(Path::new("relative.sock")).is_err());
        let long = format!("/{}", "x".repeat(MAX_ENDPOINT_BYTES));
        assert!(check_path(Path::new(&long)).is_err());
        assert!(check_path(Path::new("/run/d1-ee-lane/a.sock")).is_ok());
    }
}
