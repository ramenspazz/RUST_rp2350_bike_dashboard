//! GP9 digital tach processing for PIO0 SM0, 32 samples per FIFO word.
//! See TACH_PIO_INTEGRATION.md for hardware setup and the DMA loop.
pub const SAMPLE_RATE_HZ: u32 = 500_000;
pub const BUFFER_WORDS: usize = 256; // 8192 samples = 16.384 ms.
pub const ACTIVE_HIGH: bool = true; // false for a normally-high, active-low pulse.
pub const EVENTS_PER_REV: f64 = 1.0; // Calibrate for the actual ignition system.
pub const MIN_GAP_SAMPLES: u64 = SAMPLE_RATE_HZ as u64 / 1000;
pub const TIMEOUT_SAMPLES: u64 = SAMPLE_RATE_HZ as u64 / 2;

/// Require an exact integer sample divider so the RPM timebase matches reality.
/// 144, 150 and 200 MHz system clocks all support exactly 500 kHz.
pub fn clock_divider(system_hz: u32) -> u16 {
    assert_eq!(
        system_hz % SAMPLE_RATE_HZ,
        0,
        "PIO sample rate needs an exact divider"
    );
    let divider = system_hz / SAMPLE_RATE_HZ;
    assert!(divider >= 1 && divider <= 65535);
    divider as u16
}

/// Sticky PIO0 SM0 RXSTALL flag: sampling paused because the RX FIFO was full.
/// This is distinct from EXEC_STALLED and from merely finding the FIFO full.
pub fn capture_stalled() -> bool {
    // SAFETY: read-only access to a hardware status register; no FIFO pop or mutation.
    unsafe {
        (&*rp235x_hal::pac::PIO0::ptr())
            .fdebug()
            .read()
            .rxstall()
            .bits()
            & 1
            != 0
    }
}
/// Call once BEFORE starting PIO0 SM0, after setup. Do not clear during capture:
/// a past stall invalidates the sample-index timebase even when DMA resumes.
pub fn clear_startup_stall() {
    // SAFETY: RXSTALL is write-one-to-clear. A direct write of SM0's bit touches
    // no other SM's flags; this does not read/modify/write shared status.
    unsafe {
        (&*rp235x_hal::pac::PIO0::ptr())
            .fdebug()
            .write(|w| w.rxstall().bits(1));
    }
}

pub struct DigitalTach {
    active_high: bool,
    events_per_rev: f64,
    sample_index: u64,
    armed: bool,
    last_event: Option<u64>,
    pulse_count: u64,
    rpm: f64,
}
impl DigitalTach {
    pub fn new(active_high: bool, events_per_rev: f64) -> Self {
        assert!(events_per_rev.is_finite() && events_per_rev > 0.0);
        Self {
            active_high,
            events_per_rev,
            sample_index: 0,
            armed: false,
            last_event: None,
            pulse_count: 0,
            rpm: 0.0,
        }
    }
    pub fn rpm(&self) -> f64 {
        self.rpm
    }
    // pub fn pulse_count(&self) -> u64 {
    //     self.pulse_count
    // }
    /// Right-shifting ISR means the OLDEST sample in a full word is bit zero.
    /// This object must persist across words and DMA buffers.
    pub fn process_words(&mut self, words: &[u32]) {
        for &word in words {
            for bit in 0..32 {
                self.feed_level((word >> bit) & 1 != 0);
            }
        }
    }
    fn feed_level(&mut self, high: bool) {
        let index = self.sample_index;
        if let Some(last) = self.last_event {
            // Expire BEFORE considering an edge arriving after a long silence.
            if index - last >= TIMEOUT_SAMPLES {
                self.last_event = None;
                self.rpm = 0.0;
            }
        }
        let active = high == self.active_high;
        if !active {
            self.armed = true;
        } else if self.armed {
            self.armed = false;
            let accepted = self
                .last_event
                .map_or(true, |last| index - last >= MIN_GAP_SAMPLES);
            if accepted {
                if let Some(last) = self.last_event {
                    self.rpm = 60.0 * SAMPLE_RATE_HZ as f64
                        / ((index - last) as f64 * self.events_per_rev);
                }
                self.last_event = Some(index);
                self.pulse_count = self.pulse_count.wrapping_add(1);
            }
        }
        self.sample_index += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn across_words_and_buffers_both_polarities() {
        for active_high in [true, false] {
            let mut t = DigitalTach::new(active_high, 1.0);
            let mut words = [0u32; BUFFER_WORDS];
            // 100 Hz: 5000 samples between leading edges = 6000 RPM at 1 event/rev.
            for buffer in 0..4 {
                for (w, word) in words.iter_mut().enumerate() {
                    *word = 0;
                    for bit in 0..32 {
                        let index = buffer * BUFFER_WORDS * 32 + w * 32 + bit;
                        let active = index >= 31 && (index - 31) % 5000 < 8;
                        if active == active_high {
                            *word |= 1 << bit;
                        }
                    }
                }
                t.process_words(&words);
            }
            assert!((t.rpm() - 6000.0).abs() < 0.001);
            assert_eq!(t.pulse_count(), 7);
            let idle = if active_high { 0 } else { u32::MAX };
            for _ in 0..32 {
                t.process_words(&[idle; BUFFER_WORDS]);
            }
            assert_eq!(t.rpm(), 0.0);
            assert!(t.last_event.is_none());
        }
    }
    #[test]
    fn suppresses_startup_high_and_close_edges() {
        let mut t = DigitalTach::new(true, 1.0);
        t.process_words(&[u32::MAX]);
        assert_eq!(t.pulse_count(), 0);
        t.process_words(&[0, 0xffff_fffe, 0, 0xffff_fffe]);
        assert_eq!(t.pulse_count(), 1);
    }
}
