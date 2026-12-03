use firefly_error::{Error, ErrorKind, Result};
use firefly_hil::protocol::{HEADER_LEN, Header, decode_header};
use std::io::{self, Read, Write};
use std::time::{Duration, Instant};

use nusb::MaybeFuture;
use nusb::descriptors::TransferType;
use nusb::io::EndpointWrite;
use nusb::transfer::{Bulk, In, Out};

use crate::config::Config;

const SLOW_TRANSFER: Duration = Duration::from_millis(20);
// The square HIL trace peaked at 246 endpoint reads per 155 ms (the longest observed IMU gap).
const OUT_TRANSFERS: usize = 256;

pub(crate) trait FrameSink: Write {
    fn drain(&mut self) -> io::Result<()>;
}

trait Submit: Write {
    fn submit_frame(&mut self);
}

impl Submit for EndpointWrite<Bulk> {
    fn submit_frame(&mut self) {
        self.submit();
    }
}

struct Transfer {
    header: Header,
    ended: Instant,
    durations: [Duration; 3],
    worst: Duration,
}

/// Each frame boundary submits the buffered bytes. Session drain checks all outstanding transfers.
pub struct OutEndpoint<W = EndpointWrite<Bulk>> {
    usb: W,
    first: Option<(Instant, [u8; HEADER_LEN])>,
    last_submission: Option<Instant>,
    report_time: Instant,
    peak: Option<Transfer>,
}

impl<W: Submit> Write for OutEndpoint<W> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if self.first.is_none()
            && let Some(header) = buf.first_chunk()
        {
            self.first = Some((Instant::now(), *header));
        }
        self.usb.write(buf).inspect_err(|error| {
            if let Some((start, raw)) = &self.first
                && let Ok(h) = decode_header(raw)
            {
                log::error!(
                    "HIL OUT write failed while sending session={} seq={} kind={} elapsed_us={}: {error}",
                    h.session, h.seq, h.kind.name(), start.elapsed().as_micros()
                );
            }
        })
    }

    fn flush(&mut self) -> io::Result<()> {
        let enter = Instant::now();
        self.usb.submit_frame();
        let done = Instant::now();
        if let Some((start, raw)) = self.first.take() {
            let idle = self
                .last_submission
                .map_or(Duration::ZERO, |last| start - last);
            let worst = idle.max(done - start);
            if worst >= SLOW_TRANSFER
                && self.peak.as_ref().is_none_or(|p| p.worst < worst)
                && let Ok(header) = decode_header(&raw)
            {
                self.peak = Some(Transfer {
                    header,
                    ended: done,
                    worst,
                    durations: [idle, enter - start, done - enter],
                });
            }
        }
        self.last_submission = Some(done);
        if done - self.report_time >= Duration::from_secs(1)
            && let Some(peak) = self.peak.take()
        {
            let [idle, write, submit] = peak.durations.map(|d| d.as_micros());
            let h = peak.header;
            log::warn!(
                "HIL OUT send session={} seq={} kind={} capture_s={:.3} idle_us={idle} buffer_write_us={write} submit_us={submit} ended_ago_us={}",
                h.session,
                h.seq,
                h.kind.name(),
                h.capture_time,
                (done - peak.ended).as_micros()
            );
            self.report_time = done;
        }
        Ok(())
    }
}

impl<W: Submit> FrameSink for OutEndpoint<W> {
    fn drain(&mut self) -> io::Result<()> {
        self.usb.flush()
    }
}

pub struct HostLink {
    /// 设备句柄；接口必须活到端点线程结束。
    pub device: nusb::Device,
    /// 唯一厂商接口。
    pub interface: nusb::Interface,
    /// 下行批量 OUT 端点地址。
    pub out_endpoint: u8,
    /// 上行批量 IN 端点地址。
    pub in_endpoint: u8,
}

impl HostLink {
    /// 打开设备并认领包含上下行端点的单个厂商接口。
    ///
    /// # Errors
    /// 设备缺席、描述符不含预期接口或端点、认领失败。
    pub fn open(config: &Config) -> Result<Self> {
        let devices = nusb::list_devices()
            .wait()
            .map_err(|error| Error::caused_by(ErrorKind::Unavailable, "list USB devices", error))?;
        let mut info = None;
        for device in devices {
            if device.vendor_id() != config.usb.vendor || device.product_id() != config.usb.product
            {
                continue;
            }
            if !config.usb.serial.is_empty()
                && device.serial_number() != Some(config.usb.serial.as_str())
            {
                continue;
            }
            info = Some(device);
            break;
        }
        let info = info.ok_or_else(|| {
            Error::new(
                ErrorKind::NotFound,
                format!(
                    "找不到 HIL 设备 {:04x}:{:04x} serial={}",
                    config.usb.vendor, config.usb.product, config.usb.serial
                ),
            )
        })?;
        let device = info
            .open()
            .wait()
            .map_err(|error| Error::caused_by(ErrorKind::Unavailable, "open USB device", error))?;
        let active = device.active_configuration().map_err(|error| {
            Error::caused_by(ErrorKind::Unavailable, "active configuration", error)
        })?;
        let mut found = None;
        for interface in active.interfaces() {
            let alt = interface.first_alt_setting();
            if alt.class() == firefly_hil::INTERFACE_CLASS && alt.subclass() == config.usb.subclass
            {
                let out = bulk_endpoint(&alt, true)?;
                let inside = bulk_endpoint(&alt, false)?;
                found = Some((interface.interface_number(), out, inside));
                break;
            }
        }
        let (number, out_endpoint, in_endpoint) =
            found.ok_or_else(|| Error::new(ErrorKind::Unsupported, "缺少 HIL 厂商接口"))?;
        let interface = device.claim_interface(number).wait().map_err(|error| {
            Error::caused_by(ErrorKind::Unavailable, "claim HIL interface", error)
        })?;
        Ok(Self {
            device,
            interface,
            out_endpoint,
            in_endpoint,
        })
    }

    /// 创建传感器下行写入器与执行器上行读取器。
    ///
    /// # Errors
    /// 端点地址在认领的接口上不存在。
    pub fn split(
        self,
        write_buffer: usize,
        read_buffer: usize,
    ) -> Result<(OutEndpoint, impl Read + Send, nusb::Device, nusb::Interface)> {
        let writer = self
            .interface
            .endpoint::<Bulk, Out>(self.out_endpoint)
            .map_err(|error| {
                Error::caused_by(ErrorKind::Unavailable, "open USB endpoint", error)
                    .with_context("endpoint", self.out_endpoint)
            })?
            .writer(write_buffer)
            .with_num_transfers(OUT_TRANSFERS)
            .with_write_timeout(Duration::from_millis(100));
        let reader = self
            .interface
            .endpoint::<Bulk, In>(self.in_endpoint)
            .map_err(|error| {
                Error::caused_by(ErrorKind::Unavailable, "open USB endpoint", error)
                    .with_context("endpoint", self.in_endpoint)
            })?;
        let transfer_size = read_buffer
            .max(1)
            .checked_next_multiple_of(reader.max_packet_size())
            .filter(|&size| u32::try_from(size).is_ok())
            .ok_or_else(|| {
                Error::new(ErrorKind::OutOfRange, "USB IN transfer length exceeds u32")
            })?;
        let reader = input_stream(reader, transfer_size);
        let writer = OutEndpoint {
            usb: writer,
            first: None,
            last_submission: None,
            report_time: Instant::now(),
            peak: None,
        };
        Ok((writer, reader, self.device, self.interface))
    }
}

#[cfg(target_os = "macos")]
struct NativeInput {
    endpoint: nusb::Endpoint<Bulk, In>,
    transfer_size: usize,
}

#[cfg(target_os = "macos")]
impl Read for NativeInput {
    fn read(&mut self, dst: &mut [u8]) -> io::Result<usize> {
        let len = dst.len().min(self.transfer_size);
        if len == 0 {
            return Ok(0);
        }
        let timeout = std::num::NonZeroU32::new(100).expect("constant nonzero timeout");
        match self.endpoint.read_bulk_sync(&mut dst[..len], timeout)? {
            // An empty USB packet carries no frame bytes. Let the reader check for shutdown.
            0 => Err(io::ErrorKind::Interrupted.into()),
            n => Ok(n),
        }
    }
}

#[cfg(target_os = "macos")]
fn input_stream(endpoint: nusb::Endpoint<Bulk, In>, transfer_size: usize) -> impl Read + Send {
    io::BufReader::with_capacity(
        transfer_size,
        NativeInput {
            endpoint,
            transfer_size,
        },
    )
}

#[cfg(not(target_os = "macos"))]
fn input_stream(endpoint: nusb::Endpoint<Bulk, In>, size: usize) -> impl Read + Send {
    endpoint
        .reader(size)
        .with_num_transfers(2)
        .with_read_timeout(Duration::from_millis(100))
}

fn bulk_endpoint(alt: &nusb::descriptors::InterfaceDescriptor<'_>, out: bool) -> Result<u8> {
    for endpoint in alt.endpoints() {
        if endpoint.transfer_type() != TransferType::Bulk {
            continue;
        }
        let address = endpoint.address();
        let is_out = address & 0x80 == 0;
        if is_out == out {
            return Ok(address);
        }
    }
    Err(Error::new(
        ErrorKind::Unsupported,
        format!(
            "接口 {} 缺少批量 {} 端点",
            alt.interface_number(),
            if out { "OUT" } else { "IN" }
        ),
    ))
}

/// 打印设备、接口与端点描述符，用于出厂/接线核对。
///
/// # Errors
/// 设备无法列出或打开。
pub fn probe(config: &Config) -> Result<()> {
    let devices = nusb::list_devices()
        .wait()
        .map_err(|error| Error::caused_by(ErrorKind::Unavailable, "list USB devices", error))?;
    let mut found = false;
    for device in devices {
        println!(
            "设备 {:04x}:{:04x} serial={:?}",
            device.vendor_id(),
            device.product_id(),
            device.serial_number()
        );
        if device.vendor_id() != config.usb.vendor || device.product_id() != config.usb.product {
            continue;
        }
        found = true;
        println!(
            "设备 {:04x}:{:04x} serial={:?} speed={:?}",
            device.vendor_id(),
            device.product_id(),
            device.serial_number(),
            device.speed()
        );
        let opened = device
            .open()
            .wait()
            .map_err(|error| Error::caused_by(ErrorKind::Unavailable, "open", error))?;
        let active = opened.active_configuration().map_err(|error| {
            Error::caused_by(ErrorKind::Unavailable, "active configuration", error)
        })?;
        println!(
            "配置 {} 接口 {}",
            active.configuration_value(),
            active.num_interfaces()
        );
        for interface in active.interfaces() {
            for alt in interface.alt_settings() {
                println!(
                    "  接口 {} alt {} class=0x{:02x} subclass=0x{:02x} endpoints={}",
                    alt.interface_number(),
                    alt.alternate_setting(),
                    alt.class(),
                    alt.subclass(),
                    alt.num_endpoints()
                );
                for endpoint in alt.endpoints() {
                    println!(
                        "    端点 0x{:02x} {:?} max_packet={}",
                        endpoint.address(),
                        endpoint.transfer_type(),
                        endpoint.max_packet_size()
                    );
                }
            }
        }
    }
    if found {
        Ok(())
    } else {
        Err(Error::new(
            ErrorKind::NotFound,
            format!(
                "没有找到 {:04x}:{:04x}",
                config.usb.vendor, config.usb.product
            ),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use firefly_hil::frame::{FrameReader, FrameWriter};
    use firefly_hil::protocol::Message;

    #[derive(Default)]
    struct DelayedCompletion {
        buffered: Vec<u8>,
        delivered: Vec<u8>,
        submissions: usize,
    }

    impl Write for DelayedCompletion {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            self.buffered.write(bytes)
        }

        fn flush(&mut self) -> io::Result<()> {
            Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "completion withheld",
            ))
        }
    }

    impl Submit for DelayedCompletion {
        fn submit_frame(&mut self) {
            self.delivered.append(&mut self.buffered);
            self.submissions += 1;
        }
    }

    #[test]
    fn next_frame_reaches_receiver_before_previous_completion() {
        let sink = OutEndpoint {
            usb: DelayedCompletion::default(),
            first: None,
            last_submission: None,
            report_time: Instant::now(),
            peak: None,
        };
        let mut writer = FrameWriter::new(sink);
        writer.write_message(&Message::Ping(17)).unwrap();
        writer.write_message(&Message::Ping(18)).unwrap();
        let mut sink = writer.into_inner();
        assert_eq!(sink.usb.submissions, 2);
        let mut reader = FrameReader::new(sink.usb.delivered.as_slice());
        for (seq, value) in [(0, 17), (1, 18)] {
            let frame = reader.read_frame().unwrap();
            assert_eq!(frame.header.seq, seq);
            assert_eq!(frame.message, Message::Ping(value));
        }
        assert_eq!(sink.drain().unwrap_err().kind(), io::ErrorKind::TimedOut);
    }
}
