use super::bisync;
use crate::reg_helper::{End, Mode, Register, create_mask};
use crate::{AdxlConfig, Error, ErrorReg, FifoMode, FullRes, G4Adxl313, G12Adxl312, G16Adxl345, G200Adxl375, GRange, IntSource, MAX_BUF_LEN, Rate, Resolution, Wakeup, reg, IC314, IC375, IC346, IC345, IC344, IC343, IC313, IC312};
use core::fmt::Debug;
use core::marker::PhantomData;
use super::{i2c, spi};
use super::DelayNs;

pub use crate::{AdxlBusI2c, AdxlBusSpi};

pub type AdxlResult<T, B> = Result<T, Error<ErrorReg<<B as RegisterBus>::Error>>>;

// —————————————————————————————————————————————————————————————————————————————————————————————————
//                                             Traits
// —————————————————————————————————————————————————————————————————————————————————————————————————

/// Transport-agnostic bus trait
/// This trait needs to be implemented for the SPI, I2C bus used
#[bisync]
#[allow(async_fn_in_trait)]
pub trait RegisterBus {
    type Error: Debug;
    async fn read_register(&mut self, reg_addr: u8, buf: &mut [u8]) -> Result<(), Self::Error>;
    async fn write_register(&mut self, reg_addr: u8, buf: &[u8]) -> Result<(), Self::Error>;
}

#[bisync]
#[allow(async_fn_in_trait)]
pub trait RegisterIo<ENUM: PartialEq> {
    /// Read the registry, trim and format the data, then store it as u32.
    /// Endian conversion done based on the order specified in self.order
    async fn read<B: RegisterBus>(&self, bus: &mut B) -> Result<u32, ErrorReg<B::Error>>;
    /// Read a single field (pre-filtered)
    /// Endian conversion done based on the order specified in the data structure
    async fn read_field<B: RegisterBus>(
        &self,
        bus: &mut B,
        field_id: ENUM,
    ) -> Result<u32, ErrorReg<B::Error>>;
    /// Read multiple fields
    /// Endian conversion done based on the order specified in the data structure
    async fn read_multiple_fields<B: RegisterBus>(
        &self,
        bus: &mut B,
        field_ids: &[ENUM],
        output: &mut [u32],
    ) -> Result<(), ErrorReg<B::Error>>;
    /// Read a memory block starting at this register address into the provided buffer
    async fn read_raw_buffer<B: RegisterBus>(
        &self,
        bus: &mut B,
        buf: &mut [u8],
    ) -> Result<(), ErrorReg<B::Error>>;
    /// Write a bit sequence (given as a u32 LE) to the register
    /// Endian conversion done internally based on the order specified in the self.order
    async fn write<B: RegisterBus>(&self, bus: &mut B, val: u32) -> Result<(), ErrorReg<B::Error>>;
    /// Write the value of a single field
    /// Performs read-modify-write internally
    async fn write_field<B: RegisterBus>(
        &self,
        bus: &mut B,
        field_id: ENUM,
        value: u32,
    ) -> Result<(), ErrorReg<B::Error>>;
    /// Write to multiple fields in one transaction
    /// Performs read-modify-write internally
    async fn write_multiple_fields<B: RegisterBus>(
        &self,
        bus: &mut B,
        fields_with_values: &[(ENUM, u32)],
    ) -> Result<(), ErrorReg<B::Error>>;
    /// Writing a memory block starting at this register address
    /// Data buffer needs to be pre-ordered for the desired Endian format
    async fn write_raw_buffer<B: RegisterBus>(
        &self,
        bus: &mut B,
        val: &[u8],
    ) -> Result<(), ErrorReg<B::Error>>;
}

#[bisync]
impl<ENUM: PartialEq> RegisterIo<ENUM> for Register<ENUM> {
    // —————————————————————————————————————————— Reads ————————————————————————————————————————————

    async fn read<B: RegisterBus>(&self, bus: &mut B) -> Result<u32, ErrorReg<B::Error>> {
        if matches!(self.access, Mode::W) {
            return Err(ErrorReg::WriteOnly);
        }

        // Read bytes
        let mut raw_bytes = [0u8; 4];
        bus.read_register(self.addr, &mut raw_bytes[..self.bytes as usize]).await?;

        // Trim and convert endian
        let result = match (self.bytes, &self.order) {
            (1, _) => raw_bytes[0] as u32,

            (2, End::Little) => u16::from_le_bytes([raw_bytes[0], raw_bytes[1]]) as u32,
            (2, End::Big) => u16::from_be_bytes([raw_bytes[0], raw_bytes[1]]) as u32,

            (3, End::Little) => u32::from_le_bytes([raw_bytes[0], raw_bytes[1], raw_bytes[2], 0]),
            (3, End::Big) => u32::from_be_bytes([0, raw_bytes[0], raw_bytes[1], raw_bytes[2]]),

            (4, End::Little) => u32::from_le_bytes(raw_bytes),
            (4, End::Big) => u32::from_be_bytes(raw_bytes),
            _ => unreachable!(),
        };

        Ok(result)
    }

    async fn read_field<B: RegisterBus>(
        &self,
        bus: &mut B,
        field_id: ENUM,
    ) -> Result<u32, ErrorReg<B::Error>> {
        let mut val: [u32; 1] = [0];
        self.read_multiple_fields(bus, &[field_id], &mut val).await?;
        Ok(val[0])
    }

    async fn read_multiple_fields<B: RegisterBus>(
        &self,
        bus: &mut B,
        field_ids: &[ENUM],
        output: &mut [u32],
    ) -> Result<(), ErrorReg<B::Error>> {
        if field_ids.len() > output.len() {
            return Err(ErrorReg::BufferOverrun);
        }
        let fields = self.fields.ok_or(ErrorReg::NoFields)?;

        // Read the register once
        let raw_read = self.read(bus).await?;

        // Extract each field
        for (i, field_id) in field_ids.iter().enumerate() {
            let field = fields
                .iter()
                .find(|f| f.id == *field_id)
                .ok_or(ErrorReg::FieldNotFound)?;

            // Extract field value using mask and shift
            let mask = create_mask(field.width, field.offset);
            output[i] = (raw_read & mask) >> field.offset;
        }

        Ok(())
    }

    async fn read_raw_buffer<B: RegisterBus>(
        &self,
        bus: &mut B,
        buf: &mut [u8],
    ) -> Result<(), ErrorReg<B::Error>> {
        bus.read_register(self.addr, buf).await?;
        Ok(())
    }

    // —————————————————————————————————————————— Writes ———————————————————————————————————————————

    async fn write<B: RegisterBus>(&self, bus: &mut B, val: u32) -> Result<(), ErrorReg<B::Error>> {
        if !matches!(self.access, Mode::RW | Mode::W) {
            return Err(ErrorReg::ReadOnly);
        }

        let len = self.bytes as usize;
        let mut buf: [u8; 4] = val.to_le_bytes();

        // Reverse first N bytes if big-endian
        if matches!(self.order, End::Big) {
            buf[..len].reverse();
        }

        bus.write_register(self.addr, &buf[..len]).await?;
        Ok(())
    }

    async fn write_field<B: RegisterBus>(
        &self,
        bus: &mut B,
        field_id: ENUM,
        value: u32,
    ) -> Result<(), ErrorReg<B::Error>> {
        self.write_multiple_fields(bus, &[(field_id, value)]).await
    }

    async fn write_multiple_fields<B: RegisterBus>(
        &self,
        bus: &mut B,
        fields_with_values: &[(ENUM, u32)],
    ) -> Result<(), ErrorReg<B::Error>> {
        // write_field requires RW access because it performs read-modify-write
        if !matches!(self.access, Mode::RW) {
            return Err(ErrorReg::ReqRW);
        }

        let fields = self.fields.ok_or(ErrorReg::NoFields)?;

        let mut new_val = 0_u32;
        let mut new_mask = 0_u32;

        for (id, value) in fields_with_values {
            let field = fields
                .iter()
                .find(|f| f.id == *id)
                .ok_or(ErrorReg::FieldNotFound)?;

            // Validate value to field fit
            let max_field_val =
                if field.width == 32 { u32::MAX } else { (1u32 << field.width) - 1 };
            if *value > max_field_val {
                return Err(ErrorReg::ValueTooLarge);
            }

            // Read-modify-write
            let mask = create_mask(field.width, field.offset);
            // Appending value
            new_val |= (value << field.offset) & mask;
            // Appending mask
            new_mask |= mask;
        }

        let current_val = self.read(bus).await?;

        // Computing and writing the final value
        new_val = (current_val & !new_mask) | (new_val & new_mask);
        self.write(bus, new_val).await
    }

    #[inline]
    async fn write_raw_buffer<B: RegisterBus>(
        &self,
        bus: &mut B,
        val: &[u8],
    ) -> Result<(), ErrorReg<B::Error>> {
        if !matches!(self.access, Mode::RW | Mode::W) {
            return Err(ErrorReg::ReadOnly);
        }
        bus.write_register(self.addr, val).await?;
        Ok(())
    }
}

pub type Adxl312<B, R = G12Adxl312, Res = FullRes> = Adxl3xx<IC312, B, R, Res>;
pub type Adxl313<B, R = G4Adxl313, Res = FullRes> = Adxl3xx<IC313, B, R, Res>;
pub type Adxl343<B, R = G16Adxl345, Res = FullRes> = Adxl3xx<IC343, B, R, Res>;
pub type Adxl344<B, R = G16Adxl345, Res = FullRes> = Adxl3xx<IC344, B, R, Res>;
pub type Adxl345<B, R = G16Adxl345, Res = FullRes> = Adxl3xx<IC345, B, R, Res>;
pub type Adxl346<B, R = G16Adxl345, Res = FullRes> = Adxl3xx<IC346, B, R, Res>;
pub type Adxl375<B> = Adxl3xx<IC375, B, G200Adxl375, FullRes>;
pub type Adxl314<B> = Adxl3xx<IC314, B, G12Adxl312, FullRes>;

pub struct Adxl3xx<Model: AdxlConfig<R, Res>, B: RegisterBus, R: GRange, Res: Resolution = FullRes> {
    bus: B,
    bits_per_axis: u8,
    lsb_per_g: f32,
    is_left_justified: bool,
    _marker: PhantomData<(Model, R, Res)>,
}

#[bisync]
impl<Model: AdxlConfig<Range, Res>, Bus: RegisterBus, Range: GRange, Res: Resolution> Adxl3xx<Model, Bus, Range, Res> {
    pub async fn new(mut bus: Bus) -> AdxlResult<Self, Bus> {
        let bits_per_axis: u8 = if Res::IS_FULL_RES {
            Range::FULL_RES_BITS
        } else {
            Res::STANDARD_RES_BITS.unwrap_or(10)
        };
        let lsb_per_g = Self::calculate_lsb_per_g(bits_per_axis, Range::G_MAX);

        // Validate Device ID
        let id = reg::DEVID.read(&mut bus).await?;
        if Model::ID != id as u8 {
            return Err(Error::Init);
        }

        let justify_val = reg::DATA_FORMAT.read_field(&mut bus, reg::FL_DF::JUSTIFY).await?;
        let is_left_justified = justify_val != 0;

        reg::DATA_FORMAT.write_multiple_fields(&mut bus, &[
            (reg::FL_DF::FULL_RES, Res::RESOLUTION_BIT as u32),
            (reg::FL_DF::RANGE, Range::RANGE_BITS as u32),
        ]).await?;

        Ok(Self {
            bus,
            bits_per_axis,
            lsb_per_g,
            is_left_justified,
            _marker: PhantomData,
        })
    }

    // —————————————————————————————————————————— Init —————————————————————————————————————————————

    /// Resets the registers to the datasheet values, excluding axes offsets.
    pub async fn reset(&mut self) -> AdxlResult<(), Bus> {
        // Reset POWER CTL
        self.write_reg_addr_raw(0x2D, &[0x00]).await?;
        // Reset THRESH TAP
        self.write_reg_addr_raw(0x1D, &[0x00]).await?;

        // Reset range registers to 0x00
        for reg in 0x21..=0x2B {
            self.write_reg_addr_raw(reg, &[0x00]).await?;
        }

        // BW_RATE set to 0x0A (100Hz)
        self.write_reg_addr_raw(0x2C, &[0x0A]).await?;

        // Remaining registers
        for reg in 0x2E..=0x31 {
            self.write_reg_addr_raw(reg, &[0x00]).await?;
        }

        // Restore configured format settings
        reg::DATA_FORMAT.write_multiple_fields(&mut self.bus, &[
            (reg::FL_DF::FULL_RES, Res::RESOLUTION_BIT as u32),
            (reg::FL_DF::RANGE, Range::RANGE_BITS as u32),
        ]).await?;

        // Set Right Justify
        self.set_left_justify(false).await?;

        // FIFO_CTL
        self.write_reg_addr_raw(0x38, &[0x00]).await?;
        Ok(())
    }

    /// Initalize some sane defaults and validates the device id.
    pub async fn init_defaults(&mut self) -> AdxlResult<(), Bus> {
        self.reset().await?;

        // Fifo:  Stream | Trigger 0 | Watermark Samples
        self.set_fifo_ctl(FifoMode::Stream, false, 24).await?;

        // Set Rate
        self.set_rate(Rate::R800).await?;

        // Start measuring
        self.set_measure(true).await?;

        Ok(())
    }

    /// Sets the justification mode of the accelerometer to left-justified or right-justified
    pub async fn set_left_justify(&mut self, left_justify: bool) -> AdxlResult<(), Bus> {
        self.is_left_justified = left_justify;
        reg::DATA_FORMAT.write_field(&mut self.bus,
                                     reg::FL_DF::JUSTIFY,
                                     self.is_left_justified as u32
        ).await?;
        Ok(())
    }

    /// Change the base configuration of the accelerometer
    pub async fn into_format<NewRes: Resolution, NewRange: GRange>(self) -> AdxlResult<Adxl3xx<Model, Bus, NewRange, NewRes>, Bus>
        where Model: AdxlConfig<NewRange, NewRes> {
        Adxl3xx::new(self.bus).await
    }

    // ——————————————————————————————————————————— Raw —————————————————————————————————————————————

    /// Raw register read
    pub async fn read_reg_addr_raw(&mut self, reg_addr: u8, buf: &mut [u8]) -> AdxlResult<(), Bus> {
        self.bus
            .read_register(reg_addr, buf).await
            .map_err(ErrorReg::Bus)?;
        Ok(())
    }

    /// Raw register write
    pub async fn write_reg_addr_raw(&mut self, reg_addr: u8, buf: &[u8]) -> AdxlResult<(), Bus> {
        self.bus
            .write_register(reg_addr, buf).await
            .map_err(ErrorReg::Bus)?;
        Ok(())
    }

    // —————————————————————————————————————————— Read —————————————————————————————————————————————

    /// Device ID
    pub async fn read_device_id(&mut self) -> AdxlResult<u8, Bus> {
        Ok(reg::DEVID.read(&mut self.bus).await? as u8)
    }

    /// Fifo Status: Trigger
    pub async fn read_fifo_status_trig(&mut self) -> AdxlResult<u8, Bus> {
        Ok(reg::FIFO_STATUS.read_field(&mut self.bus, reg::FL_FS::FIFO_TRIG).await? as u8)
    }

    /// Fifo Status: Num of samples available in the FIFO buffer
    pub async fn read_fifo_status_entries(&mut self) -> AdxlResult<u8, Bus> {
        Ok(reg::FIFO_STATUS.read_field(&mut self.bus, reg::FL_FS::ENTRIES).await? as u8)
    }

    /// Read XYZ Axis data as raw byte buffer
    #[inline]
    pub async fn read_axis_raw_buf(&mut self) -> AdxlResult<[u8; 6], Bus> {
        let mut buf = [0_u8; 6];
        reg::DATAX0.read_raw_buffer(&mut self.bus, &mut buf).await?;

        Ok(buf)
    }

    /// Read XYZ Axis as a tuple of i16 values in LSB units
    pub async fn read_axis_lsb_units(&mut self) -> AdxlResult<(i16, i16, i16), Bus> {
        // Burst read 6 bytes starting from DATAX0
        let buf = self.read_axis_raw_buf().await?;

        // Extracting data
        let mut x = i16::from_le_bytes([buf[0], buf[1]]);
        let mut y = i16::from_le_bytes([buf[2], buf[3]]);
        let mut z = i16::from_le_bytes([buf[4], buf[5]]);

        // Handle left justified data format
        if self.is_left_justified {
            let shift: u8 = 16 - self.bits_per_axis;

            x >>= shift;
            y >>= shift;
            z >>= shift;
        }

        Ok((x, y, z))
    }

    /// Read XYZ Axis as a tuple of f32 values as Acceleration units in G
    pub async fn read_axis(&mut self) -> AdxlResult<(f32, f32, f32), Bus> {
        let data = self.read_axis_lsb_units().await?;

        // Convert to G
        Ok(self.convert_lsb_to_accel(data))
    }

    /// Convert from LSB to Acceleration units in G
    #[inline]
    pub fn convert_lsb_to_accel(&self, data: (i16, i16, i16)) -> (f32, f32, f32) {
        // Convert to G
        (
            data.0 as f32 / self.lsb_per_g,
            data.1 as f32 / self.lsb_per_g,
            data.2 as f32 / self.lsb_per_g,
        )
    }

    /// Read ACT_TAP_STATUS: Asleep
    pub async fn is_asleep(&mut self) -> AdxlResult<bool, Bus> {
        Ok(reg::ACT_TAP_STATUS.read_field(&mut self.bus, reg::FL_ATS::ASLEEP).await? != 0)
    }

    /// Read ACT_TAP_STATUS: ACT (X Y Z)
    pub async fn read_act_source_status(&mut self) -> AdxlResult<(bool, bool, bool), Bus> {
        let mut buf = [0_u32; 3];

        reg::ACT_TAP_STATUS.read_multiple_fields(
            &mut self.bus,
            &[
                reg::FL_ATS::ACT_X_SRC,
                reg::FL_ATS::ACT_Y_SRC,
                reg::FL_ATS::ACT_Z_SRC,
            ],
            &mut buf,
        ).await?;

        let (x, y, z) = (buf[0] != 0, buf[1] != 0, buf[2] != 0);

        Ok((x, y, z))
    }

    /// Read ACT_TAP_STATUS: TAP (X Y Z)
    pub async fn read_tap_source_status(&mut self) -> AdxlResult<(bool, bool, bool), Bus> {
        let mut buf = [0_u32; 3];

        reg::ACT_TAP_STATUS.read_multiple_fields(
            &mut self.bus,
            &[
                reg::FL_ATS::TAP_X_SRC,
                reg::FL_ATS::TAP_Y_SRC,
                reg::FL_ATS::TAP_Z_SRC,
            ],
            &mut buf,
        ).await?;

        let (x, y, z) = (buf[0] != 0, buf[1] != 0, buf[2] != 0);

        Ok((x, y, z))
    }

    #[rustfmt::skip]
    /// Read INT_SOURCE:
    /// (data_ready, single_tap, double_tap, activity, inactivity, free_fall, watermark, overrun)
    /// Interrupts are cleared once reading this register, hence why they are provided all at once!
    /// Output is a IntSource struct holding the values of the respective fields
    pub async fn read_int_source(&mut self) -> AdxlResult<IntSource, Bus> {
        let value = reg::INT_SOURCE.read(&mut self.bus).await? as u8;

        let data_ready = (value & 0b_1000_0000) != 0;
        let single_tap = (value & 0b_0100_0000) != 0;
        let double_tap = (value & 0b_0010_0000) != 0;
        let activity   = (value & 0b_0001_0000) != 0;
        let inactivity = (value & 0b_0000_1000) != 0;
        let free_fall  = (value & 0b_0000_0100) != 0;
        let watermark  = (value & 0b_0000_0010) != 0;
        let overrun    = (value & 0b_0000_0001) != 0;

        Ok(IntSource {
            data_ready,
            single_tap,
            double_tap,
            activity,
            inactivity,
            free_fall,
            watermark,
            overrun,
        })
    }

    // ——————————————————————————————————————————— Set —————————————————————————————————————————————

    /// MEASURE flag has to be set to 1 to start collecting data
    pub async fn set_measure(&mut self, on: bool) -> AdxlResult<(), Bus> {
        reg::POWER_CTL.write_field(&mut self.bus, reg::FL_PC::MEASURE, on as u32).await?;
        Ok(())
    }

    // #[rustfmt::skip]
    /// Set POWER CTL register
    pub async fn set_power_ctl(
        &mut self,
        link: bool,
        auto_sleep: bool,
        measure: bool,
        sleep: bool,
        wakeup: Wakeup,
    ) -> AdxlResult<(), Bus> {
        let value = (link as u8) << 5
            | (auto_sleep as u8) << 4
            | (measure as u8) << 3
            | (sleep as u8) << 2
            | (wakeup as u8);

        reg::POWER_CTL.write(&mut self.bus, value as u32).await?;
        Ok(())
    }

    /// Set BW_RATE - Low Power mode
    pub async fn set_low_power(&mut self, on: bool) -> AdxlResult<(), Bus> {
        reg::BW_RATE.write_field(&mut self.bus, reg::FL_BR::LOW_POWER, on as u32).await?;
        Ok(())
    }

    /// Set BW_RATE - RATE Code
    pub async fn set_rate(&mut self, rate: Rate) -> AdxlResult<(), Bus> {
        reg::BW_RATE.write_field(&mut self.bus, reg::FL_BR::RATE, rate as u32).await?;
        Ok(())
    }

    /// Start or stop DATA_FORMAT - SELF TEST
    pub async fn set_self_test(&mut self, on: bool) -> AdxlResult<(), Bus> {
        reg::DATA_FORMAT.write_field(&mut self.bus, reg::FL_DF::SELF_TEST, on as u32).await?;
        Ok(())
    }

    /// Set SPI wire mode: three wires (true) / four wires(false - default)
    pub async fn set_spi_wire_mode(&mut self, three_wire_mode: bool) -> AdxlResult<(), Bus> {
        reg::DATA_FORMAT.write_field(&mut self.bus, reg::FL_DF::SPI, three_wire_mode as u32).await?;
        Ok(())
    }

    /// Set FIFO CTL register
    pub async fn set_fifo_ctl(
        &mut self,
        fifo_mode: FifoMode,
        trigger: bool,
        watermark_samples_num: u8,
    ) -> AdxlResult<(), Bus> {
        let watermark_samples_num = watermark_samples_num.min(31);

        reg::FIFO_CTL.write_multiple_fields(&mut self.bus, &[
            (reg::FL_FC::FIFO_MODE, fifo_mode as u32),
            (reg::FL_FC::TRIGGER, trigger as u32),
            (reg::FL_FC::SAMPLES, watermark_samples_num as u32),
        ]).await?;

        Ok(())
    }

    /// Calibrates the built-in axis offsets.
    /// Returns the calibration values for reference.
    /// Runs `init_defaults` after completion.
    /// Takes a DelayNs implementation, such as `embassy_time::delay::Delay`, as a parameter, for
    /// a call that takes about 80ms.
    ///
    /// Procedure: Place the ADXL level with the Z axis oriented downwards and run this function to calibrate.
    pub async fn calibrate_axis_offsets<D: DelayNs>(&mut self, delay: &mut D) -> AdxlResult<(i8, i8, i8), Bus> {
        // Init
        self.set_measure(false).await?;
        self.clear_axis_offsets().await?;
        self.set_fifo_ctl(FifoMode::Stream, false, 24).await?;
        self.set_rate(Rate::R400).await?;
        self.set_left_justify(false).await?;
        reg::DATA_FORMAT.write_multiple_fields(&mut self.bus, &[
            (reg::FL_DF::FULL_RES, FullRes::RESOLUTION_BIT as u32), // full resolution
            (reg::FL_DF::RANGE, G16Adxl345::RANGE_BITS as u32), // full range (maps to 0b11, which works on everything)
        ]).await?;

        // Start measuring
        self.set_measure(true).await?;

        // Buffer
        let mut buf = [(0_i16, 0_i16, 0_i16); 32];

        // Waiting for buffer to fill to read the contents
        self.wait_for_fifo_entries(delay, 32).await?;

        // Reading values
        for el in buf.iter_mut() {
            *el = self.read_axis_lsb_units().await?;
        }

        let lsb_per_g: f32 = Self::calculate_lsb_per_g(Model::BITS_PER_AXIS_MAX, Model::G_MAX);
        let scale = 4;

        // Finding means
        let sum_x: i32 = buf.iter().map(|&(x, ..)| x as i32).sum();
        let sum_y: i32 = buf.iter().map(|&(_, y, _)| y as i32).sum();
        let sum_z: i32 = buf.iter().map(|&(_, _, z)| z as i32).sum();

        let n = buf.len() as i32;
        let m_x = (sum_x + n / 2) / n; // Integer rounding
        let m_y = (sum_y + n / 2) / n;
        let m_z = (sum_z + n / 2) / n;

        let x_off = -(m_x / scale) as i8;
        let y_off = -(m_y / scale) as i8;
        let z_off = -((m_z as f32 - lsb_per_g) / (scale as f32)) as i8; // remove 1g

        // Writing offsets
        self.set_axis_offsets(x_off, y_off, z_off).await?;

        // Restoring Defaults
        self.init_defaults().await?;

        Ok((x_off, y_off, z_off))
    }

    /// Waits until the FIFO holds at least `min_entries` samples, at the 400 Hz rate used by calibration.
    /// Returns `Error::Timeout` if it hasn't filled within twice the expected time.
    async fn wait_for_fifo_entries<D: DelayNs>(&mut self, delay: &mut D, min_entries: u8) -> AdxlResult<(), Bus> {
        const SAMPLE_PERIOD_US: u32 = 2_500; // 1 / 400 Hz
        let expected_us = min_entries as u32 * SAMPLE_PERIOD_US;

        // Sleep through the expected fill time, then poll once per sample for up to that long again.
        delay.delay_us(expected_us).await;
        for _ in 0..=min_entries {
            if self.read_fifo_status_entries().await? >= min_entries {
                return Ok(());
            }
            delay.delay_us(SAMPLE_PERIOD_US).await;
        }
        Err(Error::Timeout)
    }

    #[inline]
    fn calculate_lsb_per_g(total_bits_per_axis: u8, total_g: f32) -> f32 {
        (1 << (total_bits_per_axis - 1)) as f32 / total_g
    }

    /// Set the X Y Z axis offsets
    /// Can run `calibrate_axis_offsets()` for auto offset calibration
    ///
    /// User-set offset adjustments. Signed with a scale
    /// factor of 15.6 mg/LSB (that is, 0x7F = 2 g). The value stored in
    /// the offset registers is automatically added to the acceleration data
    #[inline]
    pub async fn set_axis_offsets(&mut self, x: i8, y: i8, z: i8) -> AdxlResult<(), Bus> {
        reg::OFSX.write(&mut self.bus, x as u32).await?;
        reg::OFSY.write(&mut self.bus, y as u32).await?;
        reg::OFSZ.write(&mut self.bus, z as u32).await?;
        Ok(())
    }

    /// Clear the X Y Z axis offsets
    #[inline]
    pub async fn clear_axis_offsets(&mut self) -> AdxlResult<(), Bus> {
        self.set_axis_offsets(0, 0, 0).await?;
        Ok(())
    }

    /// Set THRESH_TAP. Unsigned with a scale factor of 62.5 mg/LSB (that is, 0xFF = 16 g)
    /// A value of 0 may result in undesirable behavior if
    /// single tap/double tap interrupts are enabled.
    pub async fn set_thresh_tap(&mut self, val: u8) -> AdxlResult<(), Bus> {
        reg::THRESH_TAP.write(&mut self.bus, val as u32).await?;
        Ok(())
    }

    /// Set DUR.
    /// Unsigned time value representing the maximum time that an event must be
    /// above the THRESH_TAP threshold to qualify as a tap event. The scale factor
    /// is 625 µs/LSB. A value of 0 disables the single tap/ double tap
    /// functions.
    pub async fn set_duration(&mut self, val: u8) -> AdxlResult<(), Bus> {
        reg::DUR.write(&mut self.bus, val as u32).await?;
        Ok(())
    }

    /// Set LATENT.
    /// Unsigned time value representing the wait time from the detection of a tap event to the
    /// start of the time window (defined by the window register) during
    /// which a possible second tap event can be detected. The scale
    /// factor is 1.25 ms/LSB. A value of 0 disables the double tap function.
    pub async fn set_latent(&mut self, val: u8) -> AdxlResult<(), Bus> {
        reg::LATENT.write(&mut self.bus, val as u32).await?;
        Ok(())
    }

    /// Set WINDOW.
    /// Unsigned time value representing the amount of time after the expiration of the
    /// latency time (determined by the latent register) during which a
    /// second valid tap can begin. The scale factor is 1.25 ms/LSB. A
    /// value of 0 disables the double tap function.
    /// A value of 0 disables the double tap function.
    pub async fn set_window(&mut self, val: u8) -> AdxlResult<(), Bus> {
        reg::WINDOW.write(&mut self.bus, val as u32).await?;
        Ok(())
    }

    /// Set THRESH_ACT.
    /// Threshold value for detecting activity.
    /// Unsigned, so the magnitude of the activity event is compared with the value in the
    /// THRESH_ACT register. The scale factor is 62.5 mg/LSB. A value
    /// of 0 may result in undesirable behavior if the activity interrupt is enabled.
    pub async fn set_thresh_act(&mut self, val: u8) -> AdxlResult<(), Bus> {
        reg::THRESH_ACT.write(&mut self.bus, val as u32).await?;
        Ok(())
    }

    /// Set THRESH_INACT.
    /// Threshold value for detecting inactivity.
    /// Unsigned, so the magnitude of the activity event is compared with the value in the
    /// THRESH_ACT register. The scale factor is 62.5 mg/LSB. A value
    /// of 0 may result in undesirable behavior if the activity interrupt is enabled.
    pub async fn set_thresh_inact(&mut self, val: u8) -> AdxlResult<(), Bus> {
        reg::THRESH_INACT.write(&mut self.bus, val as u32).await?;
        Ok(())
    }

    /// Set TIME_INACT.
    /// Unsigned time value representing the amount of time that acceleration must
    /// be less than the value in the THRESH_INACT register for inactivity
    /// to be declared. The scale factor is 1 sec/LSB.
    /// The function appears unresponsive if the TIME_INACT register is set to
    /// a value less than the time constant of the output data rate.
    /// A value of 0 results in an interrupt when the output data is less than the value
    /// in the THRESH_INACT register.
    pub async fn set_time_inact(&mut self, val: u8) -> AdxlResult<(), Bus> {
        reg::TIME_INACT.write(&mut self.bus, val as u32).await?;
        Ok(())
    }

    /// Set ACT_INACT_CTL register
    /// DC - The current acceleration magnitude is compared directly with THRESH_ACT
    /// and THRESH_INACT to determine whether activity or inactivity is detected.
    /// AC - The acceleration value at the start of activity detection is taken as a reference value.
    /// New samples of acceleration are then compared to this reference value.
    ///
    /// ACT/INACT - A setting of 1 enables x-, y-, or z-axis participation in detecting activity or inactivity.
    pub async fn set_act_inact_ctl(
        &mut self,
        act_acdc: bool,
        act_x_en: bool,
        act_y_en: bool,
        act_z_en: bool,
        inact_acdc: bool,
        inact_x_en: bool,
        inact_y_en: bool,
        inact_z_en: bool,
    ) -> AdxlResult<(), Bus> {
        let value = (act_acdc as u8) << 7
            | (act_x_en as u8) << 6
            | (act_y_en as u8) << 5
            | (act_z_en as u8) << 4
            | (inact_acdc as u8) << 3
            | (inact_x_en as u8) << 2
            | (inact_y_en as u8) << 1
            | (inact_z_en as u8);

        reg::ACT_INACT_CTL.write(&mut self.bus, value as u32).await?;

        Ok(())
    }

    /// Set THRESH_FF
    /// Unsigned format, for free-fall detection. The acceleration
    /// on all axes is compared with the value in THRESH_FF to determine
    /// if a free-fall event occurred. The scale factor is 62.5 mg/LSB.
    /// Values between 300 mg and 600 mg (0x05 to 0x09) are recommended.
    pub async fn set_thresh_ff(&mut self, val: u8) -> AdxlResult<(), Bus> {
        reg::THRESH_FF.write(&mut self.bus, val as u32).await?;
        Ok(())
    }

    /// Set TIME_FF
    /// Unsigned time value representing the minimum time that the value of all axes
    /// must be less than THRESH_FF to generate a free-fall interrupt.
    /// The scale factor is 5 ms/LSB. Values between 100 / 350 ms (0x14 to 0x46) are recommended.
    pub async fn set_time_ff(&mut self, val: u8) -> AdxlResult<(), Bus> {
        reg::TIME_FF.write(&mut self.bus, val as u32).await?;
        Ok(())
    }

    /// Set TAP_AXES: Supress
    /// Setting the suppress bit suppresses double tap detection if acceleration greater
    ///  than the value in THRESH_TAP is present between taps.
    pub async fn set_tap_supress(&mut self, on: bool) -> AdxlResult<(), Bus> {
        reg::TAP_AXES.write_field(&mut self.bus, reg::FL_TA::SUPPRESS, on as u32).await?;
        Ok(())
    }

    /// Set TAP_AXES: TAP X Y Z
    /// A setting of 1 in the TAP_X enable, TAP_Y enable, or TAP_Z
    /// enable bit enables x-, y-, or z-axis participation in tap detection.
    /// A setting of 0 excludes the selected axis from participation in tap detection.
    pub async fn set_tap_axes(&mut self, tap_x: bool, tap_y: bool, tap_z: bool) -> AdxlResult<(), Bus> {
        reg::TAP_AXES.write_multiple_fields(&mut self.bus, &[
            (reg::FL_TA::TAP_X_EN, tap_x as u32),
            (reg::FL_TA::TAP_Y_EN, tap_y as u32),
            (reg::FL_TA::TAP_Z_EN, tap_z as u32),
        ]).await?;

        Ok(())
    }

    #[inline]
    /// Set INT_ENABLE register
    /// Enables their respective functions to generate interrupts
    /// It is recommended that interrupts be configured before enabling their outputs.
    pub async fn set_int_enable_direct(&mut self, value: u8) -> AdxlResult<(), Bus> {
        reg::INT_ENABLE.write(&mut self.bus, value as u32).await?;

        Ok(())
    }

    /// Set INT_ENABLE register
    /// Enables their respective functions to generate interrupts
    /// It is recommended that interrupts be configured before enabling their outputs.
    pub async fn set_int_enable(
        &mut self,
        data_ready: bool,
        single_tap: bool,
        double_tap: bool,
        activity: bool,
        inactivity: bool,
        free_fall: bool,
        watermark: bool,
        overrun: bool,
    ) -> AdxlResult<(), Bus> {
        let value = (data_ready as u8) << 7
            | (single_tap as u8) << 6
            | (double_tap as u8) << 5
            | (activity as u8) << 4
            | (inactivity as u8) << 3
            | (free_fall as u8) << 2
            | (watermark as u8) << 1
            | (overrun as u8);

        reg::INT_ENABLE.write(&mut self.bus, value as u32).await?;

        Ok(())
    }

    #[inline]
    /// Set INT_MAP register
    /// Any bits set to 0 in this register send their respective interrupts to
    /// the INT1 pin, whereas bits set to 1 send their respective interrupts
    /// to the INT2 pin. All selected interrupts for a given pin are OR’ed
    pub async fn set_int_map_direct(&mut self, value: u8) -> AdxlResult<(), Bus> {
        reg::INT_MAP.write(&mut self.bus, value as u32).await?;

        Ok(())
    }

    /// Set INT_MAP register
    /// Any bits set to 0 in this register send their respective interrupts to
    /// the INT1 pin, whereas bits set to 1 send their respective interrupts
    /// to the INT2 pin. All selected interrupts for a given pin are OR’ed
    pub async fn set_int_map(
        &mut self,
        data_ready: bool,
        single_tap: bool,
        double_tap: bool,
        activity: bool,
        inactivity: bool,
        free_fall: bool,
        watermark: bool,
        overrun: bool,
    ) -> AdxlResult<(), Bus> {
        let value = (data_ready as u8) << 7
            | (single_tap as u8) << 6
            | (double_tap as u8) << 5
            | (activity as u8) << 4
            | (inactivity as u8) << 3
            | (free_fall as u8) << 2
            | (watermark as u8) << 1
            | (overrun as u8);

        reg::INT_MAP.write(&mut self.bus, value as u32).await?;

        Ok(())
    }
}

// ————————————————————————————————————————————— I2C ———————————————————————————————————————————————

/// I2C RegisterBus implementation
#[bisync]
impl<I2C: i2c::I2c> RegisterBus for AdxlBusI2c<I2C> {
    type Error = I2C::Error;

    async fn read_register(&mut self, reg_addr: u8, buffer: &mut [u8]) -> Result<(), Self::Error> {
        self.i2c.write_read(self.addr, &[reg_addr], buffer).await
    }

    async fn write_register(&mut self, reg_addr: u8, data: &[u8]) -> Result<(), Self::Error> {
        assert!(data.len() <= MAX_BUF_LEN, "buffer too large");

        let mut buf = [0u8; MAX_BUF_LEN + 1];
        buf[0] = reg_addr;
        buf[1..data.len() + 1].copy_from_slice(data);

        self.i2c.write(self.addr, &buf[..data.len() + 1]).await
    }
}

// ————————————————————————————————————————————— SPI ———————————————————————————————————————————————

/// SPI RegisterBus implementation
#[bisync]
impl<SPI: spi::SpiDevice> RegisterBus for AdxlBusSpi<SPI> {
    type Error = SPI::Error;

    async fn read_register(&mut self, reg_addr: u8, buffer: &mut [u8]) -> Result<(), Self::Error> {
        let addr_byte = if buffer.len() > 1 {
            reg_addr | 0xC0 // multi-byte read
        } else {
            reg_addr | 0x80 // single-byte read
        };
        self.spi
            .transaction(&mut [spi::Operation::Write(&[addr_byte]), spi::Operation::Read(buffer)])
            .await
    }

    async fn write_register(&mut self, reg_addr: u8, data: &[u8]) -> Result<(), Self::Error> {
        let addr_byte = if data.len() > 1 {
            reg_addr | 0x40 // multi-byte write
        } else {
            reg_addr // single-byte write
        };

        self.spi
            .transaction(&mut [spi::Operation::Write(&[addr_byte]), spi::Operation::Write(data)])
            .await
    }
}
