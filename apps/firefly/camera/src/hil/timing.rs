use firefly_hil::ingress::SensorIngress;
use firefly_hil::protocol::Header;
use std::io::{self, Read};
use std::time::{Duration, Instant};

const REPORT_PERIOD: Duration = Duration::from_secs(1);
const SLOW: Duration = Duration::from_millis(20);

pub(super) struct Endpoint<R> {
    reader: R,
    returned: Option<Instant>,
    peak: [Duration; 2],
}

impl<R: Read> Endpoint<R> {
    pub(super) fn new(reader: R) -> Self {
        Self {
            reader,
            returned: None,
            peak: Default::default(),
        }
    }

    pub(super) fn take_times(&mut self) -> [Duration; 2] {
        std::mem::take(&mut self.peak)
    }
}

impl<R: Read> Read for Endpoint<R> {
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        let start = Instant::now();
        let result = self.reader.read(buffer);
        let end = Instant::now();
        self.peak[0] = self.peak[0].max(end - start);
        if let Some(previous) = self.returned.replace(end) {
            self.peak[1] = self.peak[1].max(start - previous);
        }
        result
    }
}

pub(super) struct Window {
    reported: Instant,
    previous_imu: Option<Instant>,
    maxima: [Duration; 4],
    slowest: Option<(Duration, Header, [Duration; 4])>,
}

impl Window {
    pub(super) fn new() -> Self {
        Self {
            reported: Instant::now(),
            previous_imu: None,
            maxima: Default::default(),
            slowest: None,
        }
    }

    pub(super) fn record(
        &mut self,
        ingress: &SensorIngress,
        header: Header,
        imu_count: usize,
        read: [Duration; 2],
        received: Instant,
    ) -> io::Result<()> {
        let now = Instant::now();
        let gap = if imu_count > 0 {
            self.previous_imu
                .replace(now)
                .map_or(Duration::ZERO, |previous| now - previous)
        } else {
            Duration::ZERO
        };
        let values = [gap, read[0], read[1], now - received];
        for (maximum, sample) in self.maxima.iter_mut().zip(values) {
            *maximum = (*maximum).max(sample);
        }
        let worst = values.into_iter().max().unwrap_or_default();
        if worst >= SLOW && self.slowest.is_none_or(|(old, _, _)| worst > old) {
            self.slowest = Some((worst, header, values));
        }
        if imu_count > 0 && now - self.reported >= REPORT_PERIOD {
            if let Some((_, h, durations)) = self.slowest.take() {
                let [imu, read, outside, dispatch] = durations.map(|d| d.as_micros());
                log::warn!(
                    "HIL OUT receive session={} seq={} kind={} capture_s={:.3} imu_gap_us={imu} read_us={read} between_reads_us={outside} dispatch_us={dispatch}",
                    h.session,
                    h.seq,
                    h.kind.name(),
                    h.capture_time
                );
            }
            ingress.publish_timing(header.capture_time, std::mem::take(&mut self.maxima))?;
            self.reported = now;
        }
        Ok(())
    }
}
