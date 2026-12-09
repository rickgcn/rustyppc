//! Host [`SerialBackend`] adapters for terminal stdio and non-blocking TCP consoles.

use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::thread;

use rustyppc_devices::serial::SerialBackend;

/// Bridges a guest serial port to the current process's `stdout` and `stdin`.
///
/// Spawns a detached reader thread for `stdin` and normalizes `\r\n` / `\n` line endings to `\r`
/// (the carriage-return convention expected by Open Firmware serial consoles).
pub struct StdioSerial {
    rx: Arc<Mutex<VecDeque<u8>>>,
}

impl StdioSerial {
    pub fn spawn() -> Self {
        let rx = Arc::new(Mutex::new(VecDeque::new()));
        let rx_bg = Arc::clone(&rx);
        let _ = thread::Builder::new()
            .name("rustyppc-stdio-rx".to_string())
            .spawn(move || {
                let mut stdin = io::stdin().lock();
                let mut buf = [0u8; 256];
                let mut prev_cr = false;
                while let Ok(n) = stdin.read(&mut buf) {
                    if n == 0 {
                        break;
                    }
                    let mut queue = rx_bg.lock().unwrap();
                    for &b in &buf[..n] {
                        if b == b'\n' {
                            if !prev_cr {
                                queue.push_back(b'\r');
                            }
                            prev_cr = false;
                        } else {
                            prev_cr = b == b'\r';
                            queue.push_back(b);
                        }
                    }
                }
            });
        Self { rx }
    }
}

impl SerialBackend for StdioSerial {
    fn write_tx(&mut self, byte: u8) {
        let mut out = io::stdout().lock();
        let _ = out.write_all(&[byte]);
        let _ = out.flush();
    }

    fn read_rx(&mut self) -> Option<u8> {
        self.rx.lock().unwrap().pop_front()
    }

    fn has_rx(&self) -> bool {
        !self.rx.lock().unwrap().is_empty()
    }
}

/// Non-blocking single-client TCP server acting as a remote host serial console.
pub struct TcpSerial {
    listener: TcpListener,
    client: Option<TcpStream>,
    rx: VecDeque<u8>,
}

impl TcpSerial {
    pub fn bind(addr: SocketAddr) -> io::Result<Self> {
        let listener = TcpListener::bind(addr)?;
        listener.set_nonblocking(true)?;
        Ok(Self {
            listener,
            client: None,
            rx: VecDeque::new(),
        })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.listener.local_addr()
    }

    fn poll_socket(&mut self) {
        if self.client.is_none()
            && let Ok((stream, _)) = self.listener.accept()
        {
            let _ = stream.set_nonblocking(true);
            let _ = stream.set_nodelay(true);
            self.client = Some(stream);
        }

        let Some(stream) = &mut self.client else {
            return;
        };
        let mut buf = [0u8; 256];
        loop {
            match stream.read(&mut buf) {
                Ok(0) => {
                    self.client = None;
                    break;
                }
                Ok(n) => self.rx.extend(&buf[..n]),
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => {
                    self.client = None;
                    break;
                }
            }
        }
    }
}

impl SerialBackend for TcpSerial {
    fn write_tx(&mut self, byte: u8) {
        self.poll_socket();
        if let Some(stream) = &mut self.client
            && stream.write_all(&[byte]).is_err()
        {
            self.client = None;
        }
    }

    fn read_rx(&mut self) -> Option<u8> {
        self.poll_socket();
        self.rx.pop_front()
    }

    fn has_rx(&self) -> bool {
        !self.rx.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    #[test]
    fn tcp_serial_bridges_tx_and_rx_over_loopback() {
        let mut server = TcpSerial::bind("127.0.0.1:0".parse().unwrap()).unwrap();
        let addr = server.local_addr().unwrap();

        let mut client = TcpStream::connect(addr).unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();

        // Guest TX -> TCP client.
        for &b in b"0 > " {
            server.write_tx(b);
        }
        let mut got = [0u8; 4];
        client.read_exact(&mut got).unwrap();
        assert_eq!(&got, b"0 > ");

        // TCP client -> Guest RX.
        client.write_all(b"ls\r").unwrap();
        let mut rx = Vec::new();
        for _ in 0..100 {
            if let Some(b) = server.read_rx() {
                rx.push(b);
                if rx.len() == 3 {
                    break;
                }
            } else {
                thread::sleep(Duration::from_millis(5));
            }
        }
        assert_eq!(rx, b"ls\r");
    }
}
