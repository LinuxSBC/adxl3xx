//! ADXL375 Accelerometer Driver
//!
//! Using embedded-hal
//! Supports I2C / SPI communications though a RegisterBus Trait
//!
//! Reference: <https://www.analog.com/media/en/technical-documentation/data-sheets/adxl375.pdf>

//! ## Example I2C:
//!
//! ```rust,ignore
//!
//! use adxl3xx as adxl;
//! ...
//!
//! // RP2040 Hal Boilerplate
//! ...
//!
//! // Setting I2C Pins
//! let sda_pin: gpio::Pin<_, gpio::FunctionI2c, _> = pins.gpio4.reconfigure();
//! let scl_pin: gpio::Pin<_, gpio::FunctionI2c, _> = pins.gpio5.reconfigure();
//!
//! // HAL I2C0 Init
//! let i2c = hal::I2C::i2c0(
//!     pac.I2C0,
//!     sda_pin,
//!     scl_pin,
//!     400.kHz(),
//!     &mut pac.RESETS,
//!     &clocks.system_clock,
//! );
//!
//! // Adxl Bus
//! let adxlbus = adxl::AdxlBusI2c {
//!     i2c:  i2c,
//!     addr: adxl::reg::ADXL_ADDR,
//! };
//!
//! // Adxl Device
//! let mut adxl: adxl::Adxl345<_, adxl::G16Adxl345, adxl::FullRes> = match adxl::Adxl345::new(adxlbus) {
//!     Ok(device) => device,
//!     Err(e) => {
//!         println!("Device init error: {:?}", e);
//!         return;
//!     }
//! };
//!
//! // Adxl Init
//! if let Err(e) = adxl.init_defaults() {
//!     println!("Init Err: {:?}", e);
//!     return;
//! }
//!
//! // Adxl Calibrate
//! println!("\n Running Calibration ...");
//! match adxl.calibrate_axis_offsets() {
//!     Ok((x,y,z)) => {
//!         println!("Calibration values | X: {x} | Y: {y} | Z: {z} |\n");
//!     }
//!     Err(e) => {
//!         println!("Err: {:?}", e);
//!     }
//! }
//!
//! // Read Axis in G
//! match adxl.read_axis() {
//!     Ok((x, y, z)) => println!("Axis | X: {x:6.3} | Y: {y:6.3} | Z: {z:6.3} |"),
//!     Err(e) => println!("Err: {:?}", e),
//! }
//!
//! // Read Axis in raw LSB units
//! match adxl.read_axis_lsb_units() {
//!     Ok((x, y, z)) => println!("Axis | X: {x:6} | Y: {y:6} | Z: {z:6} |"),
//!     Err(e) => println!("Err: {:?}", e),
//! }
//! ```

//! Example SPI Setup:
//!
//! ```rust,ignore
//!
//! use adxl3xx as adxl;
//! ...
//!
//! // RP2040 Hal Boilerplate
//! ...
//!
//! // ADXL Four wire SPI wiring:
//! // SCL >> CLK
//! // SDA >> MOSI
//! // SDO >> MISO
//! // CS  >> GPIO | Note: For power-up in SPI Mode, the ADXL CS Pin needs to be pulled to GND with a resistor.
//!
//! // SPI Pins
//! let spi_mosi = pins.gpio19.into_function::<hal::gpio::FunctionSpi>();
//! let spi_miso = pins.gpio16.into_function::<hal::gpio::FunctionSpi>();
//! let spi_sclk = pins.gpio18.into_function::<hal::gpio::FunctionSpi>();
//! let spi_cs   = pins.gpio17.into_push_pull_output_in_state(gpio::PinState::High);
//!
//! // HAL SPI Bus Init
//! let spi = hal::spi::Spi::<_, _, _, 8>::new(pac.SPI0, (spi_mosi, spi_miso, spi_sclk));
//! let spi = spi.init(
//!     &mut pac.RESETS,
//!     clocks.peripheral_clock.freq(),
//!     2.MHz(),
//!     embedded_hal::spi::MODE_3,
//! );
//!
//! // SPI Device: owns the bus and CS pin, and asserts/flushes/deasserts CS around each transaction.
//! // From the `embedded-hal-bus` crate. To share the bus with other devices, use
//! // `RefCellDevice` / `CriticalSectionDevice` (or embassy's `SpiDevice` for async) instead.
//! let spi_dev = embedded_hal_bus::spi::ExclusiveDevice::new_no_delay(spi, spi_cs).unwrap();
//!
//! // SPI Adxl Bus
//! let adxlbus = adxl::AdxlBusSpi { spi: spi_dev };
//!
//! // Adxl Device
//! let mut adxl: adxl::Adxl345<_, adxl::G16Adxl345, adxl::FullRes> = match adxl::Adxl345::new(adxlbus) {
//!     Ok(device) => device,
//!     Err(e) => {
//!         println!("Device init error: {:?}", e);
//!         return;
//!     }
//! };
//!
//! ...
//! ```

#![no_std]
#![allow(clippy::too_many_arguments)]

pub mod reg;
mod reg_helper;

use core::fmt::{Debug, Display};
use core::result::Result;

pub use reg_helper::ErrorReg;

#[path = "."]
pub mod blocking {
    #[allow(unused)] // unused when `async` feature is enabled
    use bisync2::synchronous::*;
    #[allow(unused)]
    use embedded_hal::{i2c, spi};
    use embedded_hal::delay::DelayNs;
    mod driver;
    pub use driver::*;
}

#[cfg(feature = "async")]
#[path = "."]
pub mod asynch {
    use bisync2::asynchronous::*;
    use embedded_hal_async::{i2c, spi};
    use embedded_hal_async::delay::DelayNs;
    // we're compiling `driver` twice intentionally, once for sync and once for async
    #[allow(clippy::duplicate_mod)]
    mod driver;
    pub use driver::*;
}

pub use blocking::*; // make it default to blocking to minimize API change

// —————————————————————————————————————————————————————————————————————————————————————————————————
//                                             Globals
// —————————————————————————————————————————————————————————————————————————————————————————————————

/// Temp write buffer for appending reg addr.
pub const MAX_BUF_LEN: usize = 16;

/// Resolution
pub trait Resolution {
    const RESOLUTION_BIT: u8;
    const IS_FULL_RES: bool;
    const STANDARD_RES_BITS: Option<u8>;
}
pub struct FullRes;
impl Resolution for FullRes {
    const RESOLUTION_BIT: u8 = 1;
    const IS_FULL_RES: bool = true;
    const STANDARD_RES_BITS: Option<u8> = None;
}

pub struct TenBitRes;
impl Resolution for TenBitRes {
    const RESOLUTION_BIT: u8 = 0;
    const IS_FULL_RES: bool = false;
    const STANDARD_RES_BITS: Option<u8> = Some(10);
}

/// Justify
pub struct Justify {
    is_left_justified: bool,
}

/// Trait to define the compile-time properties of a G-Range
pub trait GRange {
    const RANGE_BITS: u8;
    const FULL_RES_BITS: u8;
    const G_MAX: f32;
}

pub struct G1_5Adxl312;
pub struct G3Adxl312;
pub struct G6Adxl312;
pub struct G12Adxl312;

pub struct G0_5Adxl313;
pub struct G1Adxl313;
pub struct G2Adxl313;
pub struct G4Adxl313;

pub struct G2Adxl345;
pub struct G4Adxl345;
pub struct G8Adxl345;
pub struct G16Adxl345;

pub struct G200Adxl375;

impl GRange for G1_5Adxl312 {
    const RANGE_BITS: u8 = 0b00;
    const FULL_RES_BITS: u8 = 10;
    const G_MAX: f32 = 1.5;
}
impl GRange for G3Adxl312 {
    const RANGE_BITS: u8 = 0b01;
    const FULL_RES_BITS: u8 = 11;
    const G_MAX: f32 = 3.0;
}
impl GRange for G6Adxl312 {
    const RANGE_BITS: u8 = 0b10;
    const FULL_RES_BITS: u8 = 12;
    const G_MAX: f32 = 6.0;
}
impl GRange for G12Adxl312 {
    const RANGE_BITS: u8 = 0b11;
    const FULL_RES_BITS: u8 = 13;
    const G_MAX: f32 = 12.0;
}

impl GRange for G0_5Adxl313 {
    const RANGE_BITS: u8 = 0b00;
    const FULL_RES_BITS: u8 = 10;
    const G_MAX: f32 = 0.5;
}
impl GRange for G1Adxl313 {
    const RANGE_BITS: u8 = 0b01;
    const FULL_RES_BITS: u8 = 11;
    const G_MAX: f32 = 1.0;
}
impl GRange for G2Adxl313 {
    const RANGE_BITS: u8 = 0b10;
    const FULL_RES_BITS: u8 = 12;
    const G_MAX: f32 = 2.0;
}
impl GRange for G4Adxl313 {
    const RANGE_BITS: u8 = 0b11;
    const FULL_RES_BITS: u8 = 13;
    const G_MAX: f32 = 4.0;
}

impl GRange for G2Adxl345 {
    const RANGE_BITS: u8 = 0b00;
    const FULL_RES_BITS: u8 = 10;
    const G_MAX: f32 = 2.0;
}
impl GRange for G4Adxl345 {
    const RANGE_BITS: u8 = 0b01;
    const FULL_RES_BITS: u8 = 11;
    const G_MAX: f32 = 4.0;
}
impl GRange for G8Adxl345 {
    const RANGE_BITS: u8 = 0b10;
    const FULL_RES_BITS: u8 = 12;
    const G_MAX: f32 = 8.0;
}
impl GRange for G16Adxl345 {
    const RANGE_BITS: u8 = 0b11;
    const FULL_RES_BITS: u8 = 13;
    const G_MAX: f32 = 16.0;
}

impl GRange for G200Adxl375 {
    const RANGE_BITS: u8 = 0b11;
    const FULL_RES_BITS: u8 = 13;
    const G_MAX: f32 = 200.0;
}

/// Wakeup Bits
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Wakeup {
    Hz8 = 0b_00,
    Hz4 = 0b_01,
    Hz2 = 0b_10,
    Hz1 = 0b_11,
}

/// Fifo Mode
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum FifoMode {
    Bypass  = 0b_00,
    Fifo    = 0b_01,
    Stream  = 0b_10,
    Trigger = 0b_11,
}

/// Data Rate
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Rate {
    R3200 = 0b_1111,
    R1600 = 0b_1110,
    R800  = 0b_1101,
    R400  = 0b_1100,
    R200  = 0b_1011,
    R100  = 0b_1010,
    R50   = 0b_1001,
    R25   = 0b_1000,
    R12_5 = 0b_0111,
    R6_25 = 0b_0110,
    R3_13 = 0b_0101,
    R1_56 = 0b_0100,
    R0_78 = 0b_0011,
    R0_39 = 0b_0010,
    R0_20 = 0b_0001,
    R0_10 = 0b_0000,
}

/// Interrupt Source
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct IntSource {
    pub data_ready: bool,
    pub single_tap: bool,
    pub double_tap: bool,
    pub activity:   bool,
    pub inactivity: bool,
    pub free_fall:  bool,
    pub watermark:  bool,
    pub overrun:    bool,
}

// —————————————————————————————————————————————————————————————————————————————————————————————————
//                                              Adxl
// —————————————————————————————————————————————————————————————————————————————————————————————————

pub struct AdxlBusI2c<I2C> {
    pub i2c:  I2C,
    pub addr: u8,
}

pub struct AdxlBusSpi<SPI> {
    pub spi: SPI,
}

pub type Adxl312<B, R = G12Adxl312, Res = FullRes> = Adxl3xx<IC312, B, R, Res>;
pub type Adxl313<B, R = G4Adxl313, Res = FullRes> = Adxl3xx<IC313, B, R, Res>;
pub type Adxl343<B, R = G16Adxl345, Res = FullRes> = Adxl3xx<IC343, B, R, Res>;
pub type Adxl344<B, R = G16Adxl345, Res = FullRes> = Adxl3xx<IC344, B, R, Res>;
pub type Adxl345<B, R = G16Adxl345, Res = FullRes> = Adxl3xx<IC345, B, R, Res>;
pub type Adxl346<B, R = G16Adxl345, Res = FullRes> = Adxl3xx<IC346, B, R, Res>;
pub type Adxl375<B> = Adxl3xx<IC375, B, G200Adxl375, FullRes>;
pub type Adxl314<B> = Adxl3xx<IC314, B, G12Adxl312, FullRes>;

// Marker types for the hardware models
pub struct IC312;
pub struct IC313;
pub struct IC345;
pub type IC343 = IC345; // ADXL343 is fully intercompatible with ADXL345, so I'm just aliasing it here.
pub struct IC346;
pub type IC344 = IC346;
pub struct IC375;
pub type IC314 = IC375; // basically just an automotive-rated clone

pub trait AdxlModel {
    const ID: u8;
    const G_MAX: f32;
    const BITS_PER_AXIS_MAX: u8;
}

impl AdxlModel for IC312 { const ID: u8 = 0xE5; const G_MAX: f32 = 12.0; const BITS_PER_AXIS_MAX: u8 = 13; }
impl AdxlModel for IC313 { const ID: u8 = 0xCB; const G_MAX: f32 = 4.0; const BITS_PER_AXIS_MAX: u8 = 13; }
impl AdxlModel for IC345 { const ID: u8 = 0xE5; const G_MAX: f32 = 16.0; const BITS_PER_AXIS_MAX: u8 = 13; }
impl AdxlModel for IC346 { const ID: u8 = 0xE6; const G_MAX: f32 = 16.0; const BITS_PER_AXIS_MAX: u8 = 13; }
impl AdxlModel for IC375 { const ID: u8 = 0xE5; const G_MAX: f32 = 200.0; const BITS_PER_AXIS_MAX: u8 = 13; }

/// If a type implements this, that specific combination is legal.
pub trait AdxlConfig<R: GRange, Res: Resolution>: AdxlModel {}

impl<Res: Resolution> AdxlConfig<G1_5Adxl312, Res> for IC312 {}
impl<Res: Resolution> AdxlConfig<G3Adxl312, Res> for IC312 {}
impl<Res: Resolution> AdxlConfig<G6Adxl312, Res> for IC312 {}
impl<Res: Resolution> AdxlConfig<G12Adxl312, Res> for IC312 {}

impl<Res: Resolution> AdxlConfig<G0_5Adxl313, Res> for IC313 {}
impl<Res: Resolution> AdxlConfig<G1Adxl313, Res> for IC313 {}
impl<Res: Resolution> AdxlConfig<G2Adxl313, Res> for IC313 {}
impl<Res: Resolution> AdxlConfig<G4Adxl313, Res> for IC313 {}

// The ADXL345 allows any resolution with its specific ranges
impl<Res: Resolution> AdxlConfig<G2Adxl345, Res> for IC345 {}
impl<Res: Resolution> AdxlConfig<G4Adxl345, Res> for IC345 {}
impl<Res: Resolution> AdxlConfig<G8Adxl345, Res> for IC345 {}
impl<Res: Resolution> AdxlConfig<G16Adxl345, Res> for IC345 {}

// The ADXL346 is the same as the ADXL345, but with a different Device ID
impl<Res: Resolution> AdxlConfig<G2Adxl345, Res> for IC346 {}
impl<Res: Resolution> AdxlConfig<G4Adxl345, Res> for IC346 {}
impl<Res: Resolution> AdxlConfig<G8Adxl345, Res> for IC346 {}
impl<Res: Resolution> AdxlConfig<G16Adxl345, Res> for IC346 {}

// The ADXL375 ONLY allows G200 and FullRes
impl AdxlConfig<G200Adxl375, FullRes> for IC375 {}

// —————————————————————————————————————————————————————————————————————————————————————————————————
//                                              Error
// —————————————————————————————————————————————————————————————————————————————————————————————————

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E: Debug> {
    Init,
    Config,
    BufferLen,
    /// The device did not reach the expected state in time (e.g. the FIFO never filled).
    Timeout,
    Inner(E),
}

impl<E: Debug + Display> Display for Error<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> Result<(), core::fmt::Error> {
        match &self {
            Error::Init => write!(f, "device id mismatch"),
            Error::Config => write!(f, "configuration error"),
            Error::BufferLen => write!(f, "buffer len error"),
            Error::Timeout => write!(f, "timed out waiting for device"),
            Error::Inner(e) => Display::fmt(e, f),
        }
    }
}

impl<E: Debug> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Error::Inner(error)
    }
}
