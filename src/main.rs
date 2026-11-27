#![no_std]
#![no_main]

use embedded_graphics::{pixelcolor::Rgb565, prelude::*};
use embedded_hal::{digital::OutputPin, spi::MODE_0};
use embedded_hal_bus::spi::ExclusiveDevice;
use fugit::RateExtU32;
use rp235x_hal::{
    self as hal,
    clocks::{self, Clock},
    dma::{bidirectional, double_buffer, DMAExt},
    gpio::{FunctionI2c, FunctionPio0, FunctionSpi, PinState},
    pac,
    pio::{Buffers, PIOBuilder, PIOExt, PinDir, ShiftDirection},
    singleton,
    spi::Spi,
    I2C,
};
// use libm as math;
use mipidsi::{
    interface::SpiInterface,
    models::ST7789,
    options::{ColorInversion, ColorOrder, Orientation, Rotation},
    Builder,
};
use panic_halt as _;

mod dash_lib;
mod qwst_pad;
mod tach_pio;

/// Tell the Boot ROM about our application
#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

const XTAL_FREQ_HZ: u32 = 12_000_000u32; // 12.0 Mhz

// CPU overclock
// python3 vcocalc.py 200
// Requested: 200.0 MHz
// Achieved:  200.0 MHz
// REFDIV:    1
// FBDIV:     100 (VCO = 1200.0 MHz)
// PD1:       6
// PD2:       1
const REFDIV: u8 = 1;
const POST_DIVIDER_1: u8 = 6;
const POST_DIVIDER_2: u8 = 1;
const VCO_FREQ: u32 = 1200;

// This is output for the usb clock pll settings
// $ ./vcocalc.py 48
// Requested: 48.0 MHz
// Achieved:  48.0 MHz
// REFDIV:    1
// FBDIV:     120 (VCO = 1440.0 MHz)
// PD1:       6
// PD2:       5
const USB_REFDIV: u8 = 1;
const USB_POST_DIVIDER_1: u8 = 6;
const USB_POST_DIVIDER_2: u8 = 5;
const USB_VCO_FREQ: u32 = 1440;
const DISPLAY_INTERVAL_US: u64 = 25_000;
use embedded_hal::spi::SpiBus;

use crate::dash_lib::WHEEL_CIRCUMFERENCE_M;

#[rp235x_hal::entry]
fn main() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();

    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let mut clocks = clocks::ClocksManager::new(pac.CLOCKS);

    watchdog.enable_tick_generation((XTAL_FREQ_HZ / 1_000_000) as u16);

    let xosc = hal::xosc::setup_xosc_blocking(pac.XOSC, XTAL_FREQ_HZ.Hz())
        .map_err(clocks::InitError::XoscErr)
        .unwrap();

    pub const PLL_SYS_200MHZ: hal::pll::PLLConfig = hal::pll::PLLConfig {
        vco_freq: fugit::HertzU32::MHz(VCO_FREQ),
        refdiv: REFDIV,
        post_div1: POST_DIVIDER_1,
        post_div2: POST_DIVIDER_2,
    };

    pub const PLL_USB_48MHZ: hal::pll::PLLConfig = hal::pll::PLLConfig {
        vco_freq: fugit::HertzU32::MHz(USB_VCO_FREQ),
        refdiv: USB_REFDIV,
        post_div1: USB_POST_DIVIDER_1,
        post_div2: USB_POST_DIVIDER_2,
    };

    let pll_sys = hal::pll::setup_pll_blocking(
        pac.PLL_SYS,
        xosc.operating_frequency().into(),
        PLL_SYS_200MHZ,
        &mut clocks,
        &mut pac.RESETS,
    )
    .unwrap();

    let pll_usb = hal::pll::setup_pll_blocking(
        pac.PLL_USB,
        xosc.operating_frequency().into(),
        PLL_USB_48MHZ,
        &mut clocks,
        &mut pac.RESETS,
    )
    .unwrap();

    // Initialize the system clock to 200 MHz and USB to 48 MHz.
    clocks.init_default(&xosc, &pll_sys, &pll_usb).unwrap();

    let sio = rp235x_hal::Sio::new(pac.SIO);

    let pins = rp235x_hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    // Timer also provides the capture timestamps.
    let mut delay = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    // Hardware SPI signals.
    let mosi = pins.gpio19.into_function::<FunctionSpi>();
    let sclk = pins.gpio18.into_function::<FunctionSpi>();

    // GP32 is wheel speed; GP22 is dedicated to the digital RPM input.
    let hall = pins.gpio22.into_pull_up_input();

    // Software-controlled display signals.
    let mut cs = pins.gpio17.into_push_pull_output_in_state(PinState::High);

    let mut dc = pins.gpio16.into_push_pull_output_in_state(PinState::Low);

    let mut backlight = pins.gpio20.into_push_pull_output_in_state(PinState::Low);

    // Rust can infer the pin tuple type.
    let mut spi = Spi::<_, _, _, 8>::new(pac.SPI0, (mosi, sclk)).init(
        &mut pac.RESETS,
        clocks.peripheral_clock.freq(),
        16_000_000u32.Hz(),
        MODE_0,
    );

    // the initialization is inside a scope to free the spi, cs and dc for use with DMA
    {
        // Convert the SPI bus into a device that controls CS.
        // Timer implements Copy: this copies the timer handle.
        let spi_device = ExclusiveDevice::new(&mut spi, &mut cs, delay).unwrap();

        // Temporary transfer buffer, not a full framebuffer.
        let mut buffer = [0_u8; 512];
        let interface = SpiInterface::new(spi_device, &mut dc, &mut buffer);

        let mut display = Builder::new(ST7789, interface)
            // Native controller dimensions before rotation.
            .display_size(240, 320)
            // Landscape drawing area: 320 × 240.
            .orientation(Orientation::new().rotate(Rotation::Deg90))
            .color_order(ColorOrder::Rgb)
            .invert_colors(ColorInversion::Inverted)
            // Reset is connected to RUN on the Display Pack.
            .init(&mut delay)
            .unwrap();

        // Clear any old contents before illuminating the screen.
        display.clear(Rgb565::BLACK).unwrap();
    }
    // display now falls out of scope and no longer exists, but the physical
    // display is still initialized

    backlight.set_high().unwrap();

    dash_lib::start_wheel_capture(hall, delay);
    let mut next_frame_us = delay.get_counter().ticks();

    // GP9 receives an externally driven/pulled-up 0-3.3 V comparator signal.
    let _tach_pin = pins
        .gpio9
        .into_floating_input()
        .into_function::<FunctionPio0>();
    let (mut tach_pio_block, sm0, _sm1, _sm2, _sm3) = pac.PIO0.split(&mut pac.RESETS);
    let program = pio::pio_asm!(".wrap_target", "in pins, 1", ".wrap");
    let installed = tach_pio_block.install(&program.program).unwrap();
    let divider = tach_pio::clock_divider(clocks.system_clock.freq().to_Hz());
    let (mut tach_sm, tach_rx, _tach_tx) = PIOBuilder::from_installed_program(installed)
        .in_pin_base(9)
        .in_count(1)
        .in_shift_direction(ShiftDirection::Right)
        .autopush(true)
        .push_threshold(32)
        .buffers(Buffers::OnlyRx)
        .clock_divisor_fixed_point(divider, 0)
        .build(sm0);
    tach_sm.set_pindirs([(9, PinDir::Input)]);

    // Split once: channels 0/1 capture tach data; 2/3 transmit display tiles.
    let dma = pac.DMA.split(&mut pac.RESETS);
    let tach_a = singleton!(: [u32; tach_pio::BUFFER_WORDS] =
        [0; tach_pio::BUFFER_WORDS])
    .unwrap();
    let tach_b = singleton!(: [u32; tach_pio::BUFFER_WORDS] =
        [0; tach_pio::BUFFER_WORDS])
    .unwrap();
    let mut tach_transfer = double_buffer::Config::new((dma.ch0, dma.ch1), tach_rx, tach_a)
        .start()
        .write_next(tach_b);
    let mut tach = tach_pio::DigitalTach::new(tach_pio::ACTIVE_HIGH, tach_pio::EVENTS_PER_REV);
    let mut rpm = 0.0_f64;

    let tile = singleton!(: dash_lib::TileBuffer = dash_lib::TileBuffer::new()).unwrap();
    let rx_scratch = singleton!(: u8 = 0).unwrap();

    let mut dashboard = dash_lib::Dashboard::new();
    dashboard.update(0.0, 0.0, 1234.56); // TODO: later, initialize this with the saved value in storage each start

    let first_rect = dashboard.render_next_tile(tile).unwrap();
    cs.set_low().unwrap();
    dash_lib::begin_tile_write(&mut spi, &mut dc, first_rect).unwrap();

    let mut lcd_transfer = Some(
        bidirectional::Config::new(
            (dma.ch2, dma.ch3),
            dash_lib::TileTx::new(tile),
            spi,
            dash_lib::TileRx::new(rx_scratch, first_rect),
        )
        .start(),
    );
    let mut lcd_idle = None;

    let sda = pins
        .gpio4
        .into_pull_up_input()
        .into_function::<FunctionI2c>();
    let scl = pins
        .gpio5
        .into_pull_up_input()
        .into_function::<FunctionI2c>();
    let mut pad_bus = I2C::new_controller(
        pac.I2C0,
        sda,
        scl,
        400_000u32.Hz(),
        &mut pac.RESETS,
        clocks.system_clock.freq(),
    );
    let mut pad = qwst_pad::QwstPad::new(qwst_pad::DEFAULT_ADDRESS);
    let pad_ready = pad.init(&mut pad_bus).is_ok();
    let mut pad_errors = 0u32;
    let mut next_pad_us = delay.get_counter().ticks();

    let mut trip_meter_reading: u64 = 0; // this stores the current odometer reading in before writing in milimeters
    let mut odometer_delta: u64 = 0; // the current delta to add before updating
    let mut previous_count = dash_lib::wheel_snapshot().get_count();
    // Begin capture only after all blocking initialization is complete.
    tach_pio::clear_startup_stall();
    let _running_tach_sm = tach_sm.start();

    loop {
        // Hardware captures GP22 continuously; poll only for completed DMA buffers.
        if tach_transfer.is_done() {
            let (completed, ongoing) = tach_transfer.wait();
            assert!(
                !tach_pio::capture_stalled(),
                "Tach PIO RX FIFO stalled: sample timing is invalid"
            );
            tach.process_words(completed);
            // Requeue before input polling or rendering.
            tach_transfer = ongoing.write_next(completed);
            assert!(
                !tach_pio::capture_stalled(),
                "Tach PIO RX FIFO stalled while processing"
            );
            rpm = tach.rpm();
        }

        let now_us = delay.get_counter().ticks();
        if pad_ready && now_us >= next_pad_us {
            match pad.poll(&mut pad_bus, now_us) {
                Ok(pressed) => {
                    use dash_lib::MenuInput;
                    let event = if pressed & (qwst_pad::B | qwst_pad::MINUS) != 0 {
                        Some(MenuInput::Back)
                    } else if pressed & qwst_pad::PLUS != 0 {
                        Some(MenuInput::Open)
                    } else if pressed & qwst_pad::A != 0 {
                        Some(MenuInput::Select)
                    } else {
                        match pressed & (qwst_pad::UP | qwst_pad::DOWN) {
                            qwst_pad::UP => Some(MenuInput::Up),
                            qwst_pad::DOWN => Some(MenuInput::Down),
                            _ => None,
                        }
                    };
                    if let Some(event) = event {
                        dashboard.menu_input(event);
                    }
                }
                Err(_) => {
                    pad_errors = pad_errors.wrapping_add(1);
                    // No navigation event is generated by a failed read.
                }
            }
            // No catch-up polling burst if a loop iteration ran late.
            next_pad_us = delay.get_counter().ticks() + 10_000;
        }

        // Recover LCD resources only when BOTH DMA channels have completed.
        if lcd_transfer.as_ref().is_some_and(|t| t.is_done()) {
            let (channels, tx, mut spi, rx) = lcd_transfer.take().unwrap().wait();

            // DMA completion and the last bit leaving SPI are distinct events.
            spi.flush().unwrap();
            cs.set_high().unwrap();
            dashboard.finish_tile();

            lcd_idle = Some((channels, spi, tx.into_buffer(), rx.into_scratch()));
        }

        // Keep the existing display schedule, but only update dashboard state.
        let now_us = delay.get_counter().ticks();
        if now_us >= next_frame_us {
            let wheel = dash_lib::wheel_snapshot();
            let sample_now_us = delay.get_counter().ticks();
            let new_pulses = wheel.get_count().wrapping_sub(previous_count);
            previous_count = wheel.get_count();
            let speed_kph = dash_lib::wheel_speed(wheel, sample_now_us);
            if new_pulses > 0 {
                // add milimeters to the total delta, m * 1_000 mm / m = mm
                let distance_delta_mm = new_pulses
                    * ((1_000.0 * WHEEL_CIRCUMFERENCE_M)
                        / dash_lib::WHEEL_PULSES_PER_REV) as u64;

                odometer_delta += distance_delta_mm;
                trip_meter_reading += distance_delta_mm;
            }
            if odometer_delta >= 100_000 {
                // this is adding 100 meters or more to the odometer reading and calls a write to memory
                dashboard.update_overall_odometer(odometer_delta);
                odometer_delta = 0;
            }

            // set a value to display for the odo meter rating. This is done so the value can easily be
            // converted to any units, or display a trip value
            let display_value_mm = if true {
                trip_meter_reading
            } else {
                dashboard.get_odometer_reading() + odometer_delta
            };

            dashboard.update(
                speed_kph,
                rpm,
                display_value_mm as f64 / 1_000_000.0,
            );

            let finished_us = delay.get_counter().ticks();
            next_frame_us += DISPLAY_INTERVAL_US;
            if next_frame_us <= finished_us {
                next_frame_us +=
                    ((finished_us - next_frame_us) / DISPLAY_INTERVAL_US + 1) * DISPLAY_INTERVAL_US;
            }
        }

        // Render and launch at most ONE tile, then return to tach DMA servicing.
        if let Some((channels, mut spi, tile, rx_scratch)) = lcd_idle.take() {
            if let Some(rect) = dashboard.render_next_tile(tile) {
                cs.set_low().unwrap();
                dash_lib::begin_tile_write(&mut spi, &mut dc, rect).unwrap();

                lcd_transfer = Some(
                    bidirectional::Config::new(
                        channels,
                        dash_lib::TileTx::new(tile),
                        spi,
                        dash_lib::TileRx::new(rx_scratch, rect),
                    )
                    .start(),
                );
            } else {
                lcd_idle = Some((channels, spi, tile, rx_scratch));
            }
        }

        // No delay_ms and no loop that drains every dirty tile at once.
    }
}
