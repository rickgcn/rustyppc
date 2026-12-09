//! Non-blocking TCP transport bridging remote GDB clients to [`VmHandle::gdb_feed`].

use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};

use rustyppc_vmm::handle::VmHandle;

/// Single-client TCP listener forwarding raw GDB RSP streams to a managed VM.
pub struct GdbTcpServer {
    listener: TcpListener,
    client: Option<TcpStream>,
}

impl GdbTcpServer {
    pub fn bind(addr: SocketAddr) -> io::Result<Self> {
        let listener = TcpListener::bind(addr)?;
        listener.set_nonblocking(true)?;
        Ok(Self {
            listener,
            client: None,
        })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.listener.local_addr()
    }

    /// Accepts a pending client connection if idle, reads incoming RSP bytes, feeds `handle`,
    /// and writes any synchronous replies back to the socket.
    pub fn poll(&mut self, handle: &VmHandle) {
        if self.client.is_none()
            && let Ok((stream, peer)) = self.listener.accept()
        {
            let _ = stream.set_nonblocking(true);
            let _ = stream.set_nodelay(true);
            eprintln!("[gdb] client connected from {peer}");
            self.client = Some(stream);
        }

        let Some(stream) = &mut self.client else {
            return;
        };

        let mut buf = [0u8; 1024];
        match stream.read(&mut buf) {
            Ok(0) => {
                eprintln!("[gdb] client disconnected");
                self.client = None;
            }
            Ok(n) => match handle.gdb_feed(&buf[..n]) {
                Ok(out) => {
                    if !out.outgoing.is_empty()
                        && write_all_nonblocking(stream, &out.outgoing).is_err()
                    {
                        self.client = None;
                    }
                }
                Err(err) => {
                    eprintln!("[gdb] feed error: {err}");
                }
            },
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {}
            Err(err) => {
                eprintln!("[gdb] socket error: {err}");
                self.client = None;
            }
        }
    }

    /// Sends asynchronous GDB stop-reply bytes (from `VmmEvent::GdbOutput`) to the connected client.
    pub fn send_async(&mut self, bytes: &[u8]) {
        if bytes.is_empty() {
            return;
        }
        if let Some(stream) = &mut self.client
            && write_all_nonblocking(stream, bytes).is_err()
        {
            self.client = None;
        }
    }
}

fn write_all_nonblocking(stream: &mut TcpStream, mut data: &[u8]) -> io::Result<()> {
    while !data.is_empty() {
        match stream.write(data) {
            Ok(0) => {
                return Err(io::Error::new(
                    io::ErrorKind::WriteZero,
                    "gdb socket closed",
                ));
            }
            Ok(n) => data = &data[n..],
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            Err(e) => return Err(e),
        }
    }
    let _ = stream.flush();
    Ok(())
}
