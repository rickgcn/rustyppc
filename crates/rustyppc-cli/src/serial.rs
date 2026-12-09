//! Event-driven host [`SerialBackend`] adapters for terminal stdio and TCP consoles.

use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::net::{Shutdown, SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use rustyppc_devices::serial::SerialBackend;

struct StdioShared {
    rx: Mutex<VecDeque<u8>>,
    rx_non_empty: AtomicBool,
    notify: Mutex<Option<Arc<AtomicBool>>>,
}

/// Bridges a guest serial port to the current process's `stdout` and `stdin`.
///
/// Spawns a blocking reader thread for `stdin` and normalizes `\r\n` / `\n` line endings to `\r`
/// (the carriage-return convention expected by Open Firmware serial consoles).
pub struct StdioSerial {
    shared: Arc<StdioShared>,
}

impl StdioSerial {
    pub fn spawn() -> Self {
        let shared = Arc::new(StdioShared {
            rx: Mutex::new(VecDeque::new()),
            rx_non_empty: AtomicBool::new(false),
            notify: Mutex::new(None),
        });
        let bg = Arc::clone(&shared);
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
                    {
                        let mut queue = bg.rx.lock().unwrap();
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
                        if !queue.is_empty() {
                            bg.rx_non_empty.store(true, Ordering::Release);
                        }
                    }
                    if let Some(flag) = bg.notify.lock().unwrap().as_ref() {
                        flag.store(true, Ordering::Release);
                    }
                }
            });
        Self { shared }
    }
}

impl SerialBackend for StdioSerial {
    fn write_tx(&mut self, byte: u8) {
        let mut out = io::stdout().lock();
        let _ = out.write_all(&[byte]);
        let _ = out.flush();
    }

    fn read_rx(&mut self) -> Option<u8> {
        if !self.shared.rx_non_empty.load(Ordering::Acquire) {
            return None;
        }
        let mut queue = self.shared.rx.lock().unwrap();
        let byte = queue.pop_front();
        if queue.is_empty() {
            self.shared.rx_non_empty.store(false, Ordering::Release);
        }
        byte
    }

    fn has_rx(&self) -> bool {
        self.shared.rx_non_empty.load(Ordering::Acquire)
    }

    fn set_rx_notify(&mut self, flag: Arc<AtomicBool>) {
        let has_pending = self.shared.rx_non_empty.load(Ordering::Acquire);
        *self.shared.notify.lock().unwrap() = Some(Arc::clone(&flag));
        if has_pending {
            flag.store(true, Ordering::Release);
        }
    }
}

struct TcpSerialShared {
    rx: Mutex<VecDeque<u8>>,
    rx_non_empty: AtomicBool,
    tx_stream: Mutex<Option<TcpStream>>,
    connected: AtomicBool,
    notify: Mutex<Option<Arc<AtomicBool>>>,
    shutdown: AtomicBool,
    local_addr: SocketAddr,
}

/// Blocking-thread event-driven single-client TCP server acting as a remote host serial console.
///
/// Socket `accept` and `read` block inside a dedicated background I/O thread so the VM execution
/// thread never issues socket syscalls on its hot path.
pub struct TcpSerial {
    shared: Arc<TcpSerialShared>,
    worker: Option<JoinHandle<()>>,
}

impl TcpSerial {
    pub fn bind(addr: SocketAddr) -> io::Result<Self> {
        let listener = TcpListener::bind(addr)?;
        let local_addr = listener.local_addr()?;
        let shared = Arc::new(TcpSerialShared {
            rx: Mutex::new(VecDeque::new()),
            rx_non_empty: AtomicBool::new(false),
            tx_stream: Mutex::new(None),
            connected: AtomicBool::new(false),
            notify: Mutex::new(None),
            shutdown: AtomicBool::new(false),
            local_addr,
        });

        let bg = Arc::clone(&shared);
        let worker = thread::Builder::new()
            .name("rustyppc-tcp-serial".to_string())
            .spawn(move || run_tcp_serial_loop(listener, bg))?;

        Ok(Self {
            shared,
            worker: Some(worker),
        })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        Ok(self.shared.local_addr)
    }

    #[cfg(test)]
    fn is_connected(&self) -> bool {
        self.shared.connected.load(Ordering::Acquire)
    }
}

fn run_tcp_serial_loop(listener: TcpListener, shared: Arc<TcpSerialShared>) {
    let mut buf = [0u8; 256];
    while !shared.shutdown.load(Ordering::Acquire) {
        let Ok((mut stream, _)) = listener.accept() else {
            break;
        };
        if shared.shutdown.load(Ordering::Acquire) {
            break;
        }
        let _ = stream.set_nodelay(true);
        let _ = stream.set_read_timeout(Some(Duration::from_millis(50)));
        if let Ok(tx_clone) = stream.try_clone() {
            *shared.tx_stream.lock().unwrap() = Some(tx_clone);
            shared.connected.store(true, Ordering::Release);
        }

        while !shared.shutdown.load(Ordering::Acquire) {
            match stream.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    {
                        let mut queue = shared.rx.lock().unwrap();
                        queue.extend(&buf[..n]);
                        shared.rx_non_empty.store(true, Ordering::Release);
                    }
                    if let Some(flag) = shared.notify.lock().unwrap().as_ref() {
                        flag.store(true, Ordering::Release);
                    }
                }
                Err(err)
                    if matches!(
                        err.kind(),
                        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                    ) => {}
                Err(_) => break,
            }
        }

        shared.connected.store(false, Ordering::Release);
        *shared.tx_stream.lock().unwrap() = None;
    }
}

impl Drop for TcpSerial {
    fn drop(&mut self) {
        self.shared.shutdown.store(true, Ordering::Release);
        let had_client = if let Some(stream) = self.shared.tx_stream.lock().unwrap().take() {
            let _ = stream.shutdown(Shutdown::Both);
            true
        } else {
            false
        };
        if !had_client {
            // Wake the blocking `accept()` call on loopback when no client is connected.
            let wake_addr = if self.shared.local_addr.ip().is_unspecified() {
                if self.shared.local_addr.is_ipv4() {
                    SocketAddr::from(([127, 0, 0, 1], self.shared.local_addr.port()))
                } else {
                    SocketAddr::from(([0, 0, 0, 0, 0, 0, 0, 1], self.shared.local_addr.port()))
                }
            } else {
                self.shared.local_addr
            };
            let _ = TcpStream::connect_timeout(&wake_addr, Duration::from_millis(50));
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
    }
}

impl SerialBackend for TcpSerial {
    fn write_tx(&mut self, byte: u8) {
        if !self.shared.connected.load(Ordering::Acquire) {
            return;
        }
        let mut guard = self.shared.tx_stream.lock().unwrap();
        if let Some(stream) = guard.as_mut()
            && stream.write_all(&[byte]).is_err()
        {
            *guard = None;
            self.shared.connected.store(false, Ordering::Release);
        }
    }

    fn read_rx(&mut self) -> Option<u8> {
        if !self.shared.rx_non_empty.load(Ordering::Acquire) {
            return None;
        }
        let mut queue = self.shared.rx.lock().unwrap();
        let byte = queue.pop_front();
        if queue.is_empty() {
            self.shared.rx_non_empty.store(false, Ordering::Release);
        }
        byte
    }

    fn has_rx(&self) -> bool {
        self.shared.rx_non_empty.load(Ordering::Acquire)
    }

    fn set_rx_notify(&mut self, flag: Arc<AtomicBool>) {
        let has_pending = self.shared.rx_non_empty.load(Ordering::Acquire);
        *self.shared.notify.lock().unwrap() = Some(Arc::clone(&flag));
        if has_pending {
            flag.store(true, Ordering::Release);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    #[test]
    fn tcp_serial_bridges_tx_and_rx_over_loopback() {
        let mut server = TcpSerial::bind("127.0.0.1:0".parse().unwrap()).unwrap();
        let notify = Arc::new(AtomicBool::new(false));
        server.set_rx_notify(Arc::clone(&notify));
        let addr = server.local_addr().unwrap();

        let mut client = TcpStream::connect(addr).unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();

        for _ in 0..200 {
            if server.is_connected() {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        assert!(server.is_connected());

        // Guest TX -> TCP client.
        for &b in b"0 > " {
            server.write_tx(b);
        }
        let mut got = [0u8; 4];
        client.read_exact(&mut got).unwrap();
        assert_eq!(&got, b"0 > ");

        // TCP client -> Guest RX with event-driven notification flag.
        client.write_all(b"ls\r").unwrap();
        let mut rx = Vec::new();
        for _ in 0..200 {
            if let Some(b) = server.read_rx() {
                rx.push(b);
                if rx.len() == 3 {
                    break;
                }
            } else {
                thread::sleep(Duration::from_millis(5));
            }
        }
        assert!(notify.load(Ordering::Acquire));
        assert_eq!(rx, b"ls\r");
        assert!(!server.has_rx());
    }
}
