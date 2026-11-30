//! A small example program that shows how to use the SSD1306 display

#![no_std]
#![no_main]

// use cortex_m::asm::wfi;
//

use core::fmt::Write;

use embassy_executor::Spawner;
use embassy_rp::{
    bind_interrupts,
    i2c::{self, I2c},
    mode::Async,
    peripherals::{I2C0, I2C1},
};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;

static SENSOR_DATA: Signal<CriticalSectionRawMutex, SensorData> = Signal::new();

struct SensorData {
    temperature_celsius: f32,
    humidity_percent: f32,
    pressure_hpa: f32,
}

use embedded_graphics::{
    Drawable as _,
    draw_target::DrawTarget,
    geometry::Dimensions as _,
    mono_font::{MonoTextStyle, ascii::FONT_6X10},
    pixelcolor::BinaryColor,
    primitives::{Primitive as _, PrimitiveStyleBuilder, StrokeAlignment},
    text::{Alignment, Text},
};
use heapless::String;
use ssd1306::{
    I2CDisplayInterface, Ssd1306,
    mode::{BufferedGraphicsMode, DisplayConfig as _},
    prelude::I2CInterface,
    rotation::DisplayRotation,
    size::DisplaySize128x64,
};

use embassy_time::Timer;

use ese_2026_firmware::bme690::{self, Measurements};

use defmt::*;
use defmt_rtt as _;
use panic_probe as _;

bind_interrupts!(struct Irqs {
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
    I2C1_IRQ => i2c::InterruptHandler<I2C1>;
});

#[embassy_executor::main(
    executor = "embassy_rp::executor::Executor",
    entry = "cortex_m_rt::entry"
)]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    let sda_sensor = p.PIN_4;
    let scl_sensor = p.PIN_5;

    info!("set up i2c for gas sensor");
    let i2c_sensor = i2c::I2c::new(p.I2C0, scl_sensor, sda_sensor, Irqs, i2c::Config::default());

    spawner.spawn(unwrap!(sensor_task(i2c_sensor)));

    let sda_display = p.PIN_26;
    let scl_display = p.PIN_27;

    info!("set up i2c for display");
    let i2c_display = i2c::I2c::new(
        p.I2C1,
        scl_display,
        sda_display,
        Irqs,
        i2c::Config::default(),
    );

    spawner.spawn(unwrap!(display_task(i2c_display)))
}

type SsdDisplay<'a> = Ssd1306<
    I2CInterface<I2c<'a, Async>>,
    DisplaySize128x64,
    BufferedGraphicsMode<DisplaySize128x64>,
>;

#[embassy_executor::task]
async fn display_task(i2c_display: I2c<'static, Async>) -> ! {
    let mut display = setup_display(i2c_display);

    display.clear_buffer();

    let character_style = MonoTextStyle::new(&FONT_6X10, BinaryColor::On);

    loop {
        let measurement = SENSOR_DATA.wait().await;

        display.clear_buffer();

        let mut num_string = String::<30>::new();
        core::write!(
            num_string,
            " {}°C\n{}%\n{}mbar",
            measurement.temperature_celsius,
            measurement.humidity_percent,
            measurement.pressure_hpa
        )
        .ok();

        Text::with_alignment(
            num_string.as_str(),
            display.bounding_box().center(),
            character_style,
            Alignment::Center,
        )
        .draw(&mut display)
        .unwrap();

        display.flush().unwrap();

        info!("display updated.");

        // Timer::after_millis(1000).await;
    }
}

fn setup_display(i2c: embassy_rp::i2c::I2c<embassy_rp::mode::Async>) -> SsdDisplay {
    let interface = I2CDisplayInterface::new(i2c);
    let mut display = Ssd1306::new(interface, DisplaySize128x64, DisplayRotation::Rotate0)
        .into_buffered_graphics_mode();
    display.init().unwrap();

    //     // Auswahl einer auf dem Display lesbaren Schrift
    //     let character_style = MonoTextStyle::new(&FONT_6X10, BinaryColor::On);
    //
    //     // Auswahl eines Rahmenstils für die bounding_box
    //     let border_stroke = PrimitiveStyleBuilder::new()
    //         .stroke_color(BinaryColor::On)
    //         .stroke_width(3)
    //         .stroke_alignment(StrokeAlignment::Inside)
    //         .build();
    //
    //     // Rahmen um den Rand des Displays zeichnen
    //     display
    //         .bounding_box()
    //         .into_styled(border_stroke)
    //         .draw(&mut display)
    //         .unwrap();

    // // Zentrierten Text zeichnen
    // let text = "ESE Kongress 2026";
    // Text::with_alignment(
    //     text,
    //     display.bounding_box().center(),
    //     character_style,
    //     Alignment::Center,
    // )
    // .draw(&mut display)
    // .unwrap();

    display
}

#[embassy_executor::task]
async fn sensor_task(i2c_sensor: I2c<'static, Async>) {
    let mut bme = bme690::BME690::new(i2c_sensor);

    bme.init().await;

    // let mut temperature_celsius: f32;

    loop {
        let meassurement = bme.measure(50).await.unwrap();

        info!("temp: {}", &meassurement.temperature_celsius());
        // info!("temp: {}", &meassurement.raw_temperature());

        // temperature_celsius = meassurement.temperature_celsius();

        SENSOR_DATA.signal(SensorData {
            temperature_celsius: meassurement.temperature_celsius(),
            humidity_percent: meassurement.humidity_percent(),
            pressure_hpa: meassurement.pressure_hpa(),
        });

        info!("sensed {}", meassurement.temperature_celsius());

        Timer::after_millis(1000).await;
    }
}
