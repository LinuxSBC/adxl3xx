# ADXL375 Accelerometer Driver

This is forked from [lhndo's ADXL345 library](https://github.com/lhndo/lh-adxl345) and focuses on porting the library to the ADXL375 high-G accelerometer, as well as other ADXL accelerometers that have the same interface. At the moment, this includes the ADXL375, ADXL343, ADXL345, ADXL346, ADXL312, ADXL313, and ADXL314.

Based on **embedded-hal**  
Supports I2C / SPI communications though a generic RegisterBus Trait.  
Optional `defmt` feature derives `defmt::Format` for all public types, including errors.  

<br>

Reference: <https://www.analog.com/media/en/technical-documentation/data-sheets/adxl345.pdf>


![](assets/console.gif)


The examples below are generic over the `embedded-hal` traits, so they work with any HAL: pass in the
I2C/SPI peripheral and delay your HAL gives you (for example `rp2040_hal::I2C::i2c0(..)` and a `cortex_m::delay::Delay`).

## Example I2C

```rust
use adxl3xx::{Adxl375, AdxlBusI2c, AdxlResult, reg::ADXL_ADDR};
use embedded_hal::{delay::DelayNs, i2c::I2c};

fn run<I: I2c, D: DelayNs>(i2c: I, delay: &mut D) -> AdxlResult<(), AdxlBusI2c<I>> {
    // Use `reg::ADXL_ADDR_ALT` if the ALT ADDRESS pin is pulled high
    let bus = AdxlBusI2c { i2c, addr: ADXL_ADDR };

    // Validates the device ID and applies the range/resolution from the type
    let mut adxl = Adxl375::new(bus)?;
    adxl.init_defaults()?;

    // Before calibrating, lay the board flat with the chip facing up (Z reads +1 g)
    let (x_off, y_off, z_off) = adxl.calibrate_axis_offsets(delay)?;

    // Acceleration in G
    let (x, y, z) = adxl.read_axis()?;

    // Raw LSB units
    let (x_raw, y_raw, z_raw) = adxl.read_axis_lsb_units()?;

    Ok(())
}
```

## Example SPI

The driver takes an [`SpiDevice`](https://docs.rs/embedded-hal/latest/embedded_hal/spi/trait.SpiDevice.html), which owns
the chip-select pin and handles CS and flushing around each transaction. To build one from a HAL's SPI bus and a CS pin,
use the [`embedded-hal-bus`](https://docs.rs/embedded-hal-bus) crate:
`ExclusiveDevice::new_no_delay(spi_bus, cs_pin)` for a dedicated bus, or `RefCellDevice` / `CriticalSectionDevice` to share it.

Wiring (four-wire SPI): SCL → CLK, SDA → MOSI, SDO → MISO, CS → GPIO. Configure the bus for `embedded_hal::spi::MODE_3`.
For power-up in SPI mode, the ADXL's CS pin needs to be pulled to GND with a resistor.

```rust
use adxl3xx::{Adxl345, AdxlBusSpi, AdxlResult, G4Adxl345};
use embedded_hal::spi::SpiDevice;

fn run<S: SpiDevice>(spi: S) -> AdxlResult<(), AdxlBusSpi<S>> {
    let bus = AdxlBusSpi { spi };

    // Range (and optionally resolution) are type parameters, checked at compile time against the model
    let mut adxl: Adxl345<_, G4Adxl345> = Adxl345::new(bus)?;
    adxl.init_defaults()?;

    let (x, y, z) = adxl.read_axis()?;

    Ok(())
}
```

## Async

Enable the `async` feature to get `adxl3xx::asynch`, which has the same API built on `embedded-hal-async`:
import from `adxl3xx::asynch` in place of `adxl3xx` and add `.await` to each call. See the `asynch` module docs for an example.
