//! A minimal driver skeleton for the Bosch BME690 gas sensor.
//!
//! Refer to the datasheet for more info
//! <https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bme690-ds001.pdf>
//!
//! There are also drivers around for the BME680, which is quite similar.
//! You might get some inspiration from there
//! e.g. <https://github.com/embedded-drivers/embedded-drivers/blob/main/bme680/src/lib.rs>

use defmt::info;
use embedded_hal_async::delay::DelayNs;

/// 7-bit I2C address, SDO is HIGH
pub const ADDRESS: u8 = 0x77;

/// Expected chip ID register (`0xD0`) value
pub const CHIP_ID: u8 = 0x61;

/// Expected Variant ID for the BME690 (reg `0xF0`)
pub const VARIANT_ID: u8 = 0x02;

pub mod regs {
    /// `Chip_Id`
    pub const CHIP_ID: u8 = 0xD0;

    /// `Variant_Id`
    pub const VARIANT_ID: u8 = 0xF0;


    /// `res_heat_val`: heater resistance correction, start of calibration block 3.
    pub const RES_HEAT_VAL: u8 = 0x00;

    
    /// Start of calibration block 1 (`0x8A..=0xA0`).
    pub const COEFF1: u8 = 0xE9;
    /// `reset`: write `0xB6` to trigger a soft reset.
    pub const SOFT_RESET: u8 = 0xE0;
    /// Start of calibration block 2 (`0xE1..=0xEE`).
    pub const COEFF2: u8 = 0xE1;

    /// Length of calibration block 1.
    pub const COEFF1_LEN: usize = 23;
    /// Length of calibration block 2.
    pub const COEFF2_LEN: usize = 14;
    /// Length of calibration block 3 (`0x00..=0x04`).
    pub const COEFF3_LEN: usize = 5;
    /// Length of the concatenated calibration image.
    pub const CALIBRATION_LEN: usize = COEFF1_LEN + COEFF2_LEN + COEFF3_LEN;
}

/// Calibration coefficients, named after Bosch's `struct bme68x_calib_data`.
///
/// All fields are public so that a calibration image read elsewhere can be fed
/// to the compensation functions, but normal use only requires [`BME680::init`]
/// to read them from the device.
#[derive(Debug, Default, Clone, Copy)]
pub struct CalibrationData {
    /// Temperature coefficient 1.
    pub par_t1: u16,
    /// Temperature coefficient 2.
    pub par_t2: i16,
    /// Temperature coefficient 3.
    pub par_t3: i8,
    /// Pressure coefficient 1.
    pub par_p1: u16,
    /// Pressure coefficient 2.
    pub par_p2: i16,
    /// Pressure coefficient 3.
    pub par_p3: i8,
    /// Pressure coefficient 4.
    pub par_p4: i16,
    /// Pressure coefficient 5.
    pub par_p5: i16,
    /// Pressure coefficient 6.
    pub par_p6: i8,
    /// Pressure coefficient 7.
    pub par_p7: i8,
    /// Pressure coefficient 8.
    pub par_p8: i16,
    /// Pressure coefficient 9.
    pub par_p9: i16,
    /// Pressure coefficient 10.
    pub par_p10: u8,
    /// Humidity coefficient 1.
    pub par_h1: u16,
    /// Humidity coefficient 2.
    pub par_h2: u16,
    /// Humidity coefficient 3.
    pub par_h3: i8,
    /// Humidity coefficient 4.
    pub par_h4: i8,
    /// Humidity coefficient 5.
    pub par_h5: i8,
    /// Humidity coefficient 6.
    pub par_h6: u8,
    /// Humidity coefficient 7.
    pub par_h7: i8,
    /// Gas heater coefficient 1.
    pub par_gh1: i8,
    /// Gas heater coefficient 2.
    pub par_gh2: i16,
    /// Gas heater coefficient 3.
    pub par_gh3: i8,
    /// Heater resistance range.
    pub res_heat_range: u8,
    /// Heater resistance correction value.
    pub res_heat_val: i8,
    /// Gas range switching error. Bosch parses this as a **signed** value.
    pub range_sw_err: i8,
}

/// Soft reset command written to [`regs::SOFT_RESET`].
pub const SOFT_RESET_COMMAND: u8 = 0xB6;

impl CalibrationData {
    /// Placeholder used until `init` reads the real values from the device.
    pub fn new() -> Self {
        Self::default()
    }

    /// Decode the three calibration blocks exactly as Bosch's `get_calib_data`.
    ///
    /// `raw` is the concatenation of block 1 (`0x8A..=0xA0`), block 2
    /// (`0xE1..=0xEE`) and block 3 (`0x00..=0x04`).
    fn from_raw(raw: &[u8; regs::CALIBRATION_LEN]) -> Self {
        Self {
            par_t1: u16::from_le_bytes([raw[31], raw[32]]),
            par_t2: i16::from_le_bytes([raw[0], raw[1]]),
            par_t3: raw[2] as i8,
            par_p1: u16::from_le_bytes([raw[4], raw[5]]),
            par_p2: i16::from_le_bytes([raw[6], raw[7]]),
            par_p3: raw[8] as i8,
            par_p4: i16::from_le_bytes([raw[10], raw[11]]),
            par_p5: i16::from_le_bytes([raw[12], raw[13]]),
            par_p6: raw[15] as i8,
            par_p7: raw[14] as i8,
            par_p8: i16::from_le_bytes([raw[18], raw[19]]),
            par_p9: i16::from_le_bytes([raw[20], raw[21]]),
            par_p10: raw[22],
            // par_h1 lives in the low nibble of 0xE2 and the whole of 0xE3,
            // par_h2 in the high nibble of 0xE2 and the whole of 0xE1.
            par_h1: ((raw[25] as u16) << 4) | (raw[24] as u16 & 0x0F),
            par_h2: ((raw[23] as u16) << 4) | (raw[24] as u16 >> 4),
            par_h3: raw[26] as i8,
            par_h4: raw[27] as i8,
            par_h5: raw[28] as i8,
            par_h6: raw[29],
            par_h7: raw[30] as i8,
            par_gh1: raw[35] as i8,
            par_gh2: i16::from_le_bytes([raw[33], raw[34]]),
            par_gh3: raw[36] as i8,
            res_heat_range: (raw[39] & 0x30) / 16,
            res_heat_val: raw[37] as i8,
            range_sw_err: ((raw[41] & 0xF0) as i8) / 16,
        }
    }
}

/// BME690 driver
pub struct BME690<I2C: embedded_hal_async::i2c::I2c> {
    addr: u8,
    i2c: I2C,
    calibrated: bool,
    pub calib: CalibrationData,
}

impl<I2C: embedded_hal_async::i2c::I2c> BME690<I2C> {
    /// Create a driver for the BME690 sensor
    ///
    /// This does not configure anything on the sensor.
    /// We might need an `init` procedure to take care of some things before measuring...
    pub fn new(i2c: I2C) -> Self {
        Self { 
            addr: ADDRESS,
            i2c,
            calibrated: false,
            calib: CalibrationData::new(),
        }
    }

    pub async fn init(&mut self) {
        let mut chip_id = [0u8; 1];

        info!("Read CHIP_ID");
        // To read a register, we need to do a write_read, i.e., first write
        // the address of the register we want to read and then read from the bus.
        // There is a conveniece method for this in embedded-hal
        self.i2c
            .write_read(ADDRESS, &[regs::CHIP_ID], &mut chip_id)
            .await
            .unwrap();

        defmt::assert_eq!(chip_id[0], CHIP_ID, "Chip ID should match");

        let mut variant_id = [0u8; 1];
        info!("Read VARIANT_ID");
        self.i2c
            .write_read(ADDRESS, &[regs::VARIANT_ID], &mut variant_id)
            .await
            .unwrap();

        defmt::assert_eq!(variant_id[0], VARIANT_ID, "Variant ID should match");

        self.read_calibration().await.unwrap();

        info!("Calibrated: {}",  &self.calibrated);

        info!("CHIP_ID and VARIANT_ID match!");
    }

    /// Soft reset the sensor and wait for it to come back.
    ///
    /// Writes `0xB6` to register `0xE0` and waits 10 ms, which is Bosch's
    /// `BME68X_PERIOD_RESET` (10000 microseconds). The calibration data is kept,
    /// but the driver is marked uncalibrated so the next [`BME680::measure`]
    /// fails with [`Error::NotCalibrated`] until `init` runs again.
    pub async fn reset(&mut self, mut delay: impl DelayNs) -> Result<(), Error<I2C::Error>> {
        self.write_reg(regs::SOFT_RESET, SOFT_RESET_COMMAND).await?;

        delay.delay_ms(10).await;

        self.calibrated = false;

        Ok(())
    }

    /// Read and store the calibration data. Also called by [`BME680::init`].
    async fn read_calibration(&mut self) -> Result<(), Error<I2C::Error>> {
        let mut raw = [0u8; regs::CALIBRATION_LEN];
        let split = regs::COEFF1_LEN + regs::COEFF2_LEN;
        self.read_regs(regs::COEFF1, &mut raw[..regs::COEFF1_LEN]).await?;
        self.read_regs(regs::COEFF2, &mut raw[regs::COEFF1_LEN..split]).await?;
        self.read_regs(regs::RES_HEAT_VAL, &mut raw[split..]).await?;

        self.calib = CalibrationData::from_raw(&raw);
        self.calibrated = true;

        Ok(())
    }

    /// Read consecutive registers into `buf`.
    pub async fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        self.i2c.write_read(self.addr, &[reg], buf).await?;
        Ok(())
    }

    /// Write one register.
    pub async fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Error<I2C::Error>> {
        self.i2c.write(self.addr, &[reg, val]).await?;
        Ok(())
    }
}


/// Errors returned by the BME680 driver.
#[derive(Debug)]
pub enum Error<E> {
    /// Error from the underlying I2C bus.
    Bus(E),
    /// The chip ID register (`0xD0`) did not read [`CHIP_ID`]. The payload is
    /// the value that was read.
    InvalidDevice(u8),
    /// A measurement was requested before the calibration data had been read.
    /// Call `init` first.
    NotCalibrated,
    /// The sensor did not report a new measurement within the driver's polling
    /// limit.
    Timeout,
}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Error::Bus(error)
    }
}
