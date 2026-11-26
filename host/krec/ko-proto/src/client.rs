//! A host connection to kbridge: TCP for control (`KOQ1` requests, `KOL1` labels), UDP for the stream.
//! kbridge serves one host at a time; while another is attached it sends no config preamble.

use crate::decode::{Decoder, Event};
use crate::wire::*;
use socket2::{Domain, Protocol, Socket, Type};
use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::time::{Duration, Instant};

pub struct Client {
    ctl: TcpStream,
    udp: UdpSocket,
    kiwi: SocketAddr,
    pub config: KiwiConfig,
    got_data: bool,
    t_hello: Option<Instant>,
    pub decoder: Decoder,
    buf: Vec<u8>,
    ctl_in: Vec<u8>,
}

impl Client {
    pub fn connect(host: &str, port: u16, timeout: Duration) -> io::Result<Client> {
        let kiwi = (host, port)
            .to_socket_addrs()?
            .find(|a| a.is_ipv4())
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, format!("no IPv4 address for {host}")))?;
        let mut ctl = TcpStream::connect_timeout(&kiwi, timeout)?;
        ctl.set_nodelay(true)?;
        ctl.set_read_timeout(Some(Duration::from_secs(5)))?;
        ctl.write_all(HELLO_TCP)?;
        let mut cfg = [0u8; KOC2_LEN];
        ctl.read_exact(&mut cfg).map_err(|e| {
            io::Error::new(e.kind(), format!("no config preamble from kbridge (is another host client attached?): {e}"))
        })?;
        let config = KiwiConfig::parse(&cfg)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "not a kiwi-offload kbridge (bad preamble)"))?;
        if !config.packed {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "kbridge is not in packed (wb2) mode"));
        }
        ctl.set_nonblocking(true)?;

        let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
        let _ = s.set_recv_buffer_size(32 << 20); // 85 Mbit/s: absorb scheduling hiccups (the OS may cap it)
        s.bind(&"0.0.0.0:0".parse::<SocketAddr>().unwrap().into())?;
        let udp: UdpSocket = s.into();
        Ok(Client { ctl, udp, kiwi, config, got_data: false, t_hello: None, decoder: Decoder::new(), buf: vec![0; 65536], ctl_in: Vec::new() })
    }

    pub fn send(&mut self, r: &Request) -> io::Result<()> {
        self.write_ctl(&r.to_bytes())
    }
    pub fn label(&mut self, slice: Option<u32>, text: &str) -> io::Result<()> {
        self.write_ctl(&label_bytes(slice, text))
    }
    fn write_ctl(&mut self, b: &[u8]) -> io::Result<()> {
        self.ctl.set_nonblocking(false)?;
        let r = self.ctl.write_all(b);
        self.ctl.set_nonblocking(true)?;
        r
    }

    /// The UDP receive buffer the OS actually granted (bytes).
    pub fn recv_buffer(&self) -> usize {
        socket2::SockRef::from(&self.udp).recv_buffer_size().unwrap_or(0)
    }

    /// Receive and decode for up to `timeout`. Errors when kbridge closes the control connection.
    pub fn poll(&mut self, timeout: Duration, out: &mut dyn FnMut(Event)) -> io::Result<()> {
        let t_end = Instant::now() + timeout;
        loop {
            let now = Instant::now();
            if !self.got_data && self.t_hello.map_or(true, |t| now - t >= Duration::from_millis(500)) {
                self.udp.send_to(HELLO_UDP, self.kiwi)?; // until data flows (kbridge learns our address from it)
                self.t_hello = Some(now);
            }
            let mut rd = [0u8; 4096];
            match self.ctl.read(&mut rd) {
                Ok(0) => return Err(io::Error::new(io::ErrorKind::ConnectionAborted, "kbridge closed the connection")),
                Ok(n) => {
                    // kbridge's replies on the control connection: 'KOJ1' {magic, length} + JSON (op 10)
                    self.ctl_in.extend_from_slice(&rd[..n]);
                    while self.ctl_in.len() >= 8 {
                        let (magic, len) = (le32(&self.ctl_in, 0), le32(&self.ctl_in, 4) as usize);
                        if magic != crate::KOJ1 || len > 1 << 20 {
                            self.ctl_in.clear(); // (nothing else is sent on it)
                            break;
                        }
                        if self.ctl_in.len() < 8 + len {
                            break;
                        }
                        if let Some(i) = crate::KiwiInfo::parse(&self.ctl_in[8..8 + len]) {
                            out(Event::Info(Box::new(i)));
                        }
                        self.ctl_in.drain(..8 + len);
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {}
                Err(e) => return Err(e),
            }
            let left = t_end.saturating_duration_since(now);
            if left.is_zero() {
                return Ok(());
            }
            self.udp.set_read_timeout(Some(left.min(Duration::from_millis(50)).max(Duration::from_millis(1))))?;
            match self.udp.recv_from(&mut self.buf) {
                Ok((n, src)) if src.ip() == self.kiwi.ip() => {
                    self.got_data = true;
                    let buf = std::mem::take(&mut self.buf);
                    self.decoder.datagram(&buf[..n], out);
                    self.buf = buf;
                    // drain whatever else is queued without waiting
                    self.udp.set_nonblocking(true)?;
                    loop {
                        match self.udp.recv_from(&mut self.buf) {
                            Ok((n, src)) if src.ip() == self.kiwi.ip() => {
                                let buf = std::mem::take(&mut self.buf);
                                self.decoder.datagram(&buf[..n], out);
                                self.buf = buf;
                            }
                            Ok(_) => {}
                            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                            Err(e) => {
                                self.udp.set_nonblocking(false)?;
                                return Err(e);
                            }
                        }
                        if Instant::now() >= t_end {
                            break;
                        }
                    }
                    self.udp.set_nonblocking(false)?;
                }
                Ok(_) => {}
                Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => {}
                Err(e) => return Err(e),
            }
        }
    }
}
