/***********************************************************************/
/* INCLUDES                                                            */
/***********************************************************************/

use defmt::info;
use embedded_hal_async::delay::DelayNs;
use embassy_time::Timer;

/***********************************************************************/
/* DEFINES                                                             */
/***********************************************************************/

/***********************************************************************/
/* TYPES                                                               */
/***********************************************************************/

/// One compensated measurement.
///
/// The `raw_*` accessors return the ADC values exactly as they appeared in the
/// sensor's measurement field. The public fields hold Bosch's integer
/// compensation results, so integer-only users never have to touch floating
/// point; the `f32` accessors are a convenience with a single conversion at the
/// end.
#[derive(Debug, Clone, Copy)]
pub struct Measurements {
    raw_temperature: u32,
    // raw_pressure: u32,
    // raw_humidity: u16,
    // raw_gas_resistance: u16,
    // gas_range: u8,
    /// Compensated temperature in hundredths of a degree Celsius.
    pub temperature: i32,
    // /// Compensated pressure in pascal.
    // pub pressure: u32,
    // /// Compensated relative humidity in thousandths of a percent.
    // pub humidity: u32,
    // /// Compensated gas resistance in ohms. Bosch's `gasm_valid` flag says
    // /// whether this value is meaningful; the resistance also drifts and needs
    // /// burn-in, so treat it as a relative air-quality signal, not a calibrated
    // /// reading.
    // pub gas_resistance: u32,
    // /// Bosch `gasm_valid`: the gas measurement completed.
    // pub gas_valid: bool,
    // /// Bosch `heat_stab`: the gas heater reached its set point, so
    // /// `gas_resistance` is trustworthy.
    // pub heat_stable: bool,
}

impl Measurements {
    /// Compensated temperature in degrees Celsius.
    pub fn temperature_celsius(&self) -> f32 {
        self.temperature as f32 / 100.0
    }

    // /// Compensated pressure in pascal.
    // pub fn pressure_pa(&self) -> u32 {
    //     self.pressure
    // }

    // /// Compensated pressure in hectopascal.
    // pub fn pressure_hpa(&self) -> f32 {
    //     self.pressure as f32 / 100.0
    // }

    // /// Compensated relative humidity in percent.
    // pub fn humidity_percent(&self) -> f32 {
    //     self.humidity as f32 / 1000.0
    // }

    // /// Compensated gas resistance in ohms.
    // pub fn gas_resistance_ohms(&self) -> f32 {
    //     self.gas_resistance as f32
    // }

    /// Raw 20-bit temperature ADC value.
    pub fn raw_temperature(&self) -> u32 {
        self.raw_temperature
    }

    // /// Raw 20-bit pressure ADC value.
    // pub fn raw_pressure(&self) -> u32 {
    //     self.raw_pressure
    // }

    // /// Raw 16-bit humidity ADC value.
    // pub fn raw_humidity(&self) -> u16 {
    //     self.raw_humidity
    // }

    // /// Raw 10-bit gas resistance ADC value.
    // pub fn raw_gas_resistance(&self) -> u16 {
    //     self.raw_gas_resistance
    // }

    // /// Gas range index (0..=15) used to interpret [`Self::raw_gas_resistance`].
    // pub fn gas_range(&self) -> u8 {
    //     self.gas_range
    // }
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

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Error::Bus(error)
    }
}

/***********************************************************************/
/* GLOBAL CONSTANTS                                                    */
/***********************************************************************/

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

    /// `res_heat_range`: heater resistance range, start of the calibration block
    /// read that also covers [`RES_HEAT_VAL`].
    pub const RES_HEAT_RANGE: u8 = 0x02;
    /// `range_sw_err`: gas range switching error.
    pub const RANGE_SW_ERR: u8 = 0x04;

    /// `field0`: start of the 17-byte measurement field.
    pub const FIELD0: u8 = 0x1D;
    /// `field0` bit 7: a new measurement is ready.
    pub const FIELD_NEW_DATA: u8 = 0x80;
    /// `field14` bit 5: the gas measurement is valid (`gasm_valid`).
    pub const FIELD_GAS_VALID: u8 = 0x20;
    /// `field14` bit 4: the heater reached its set point (`heat_stab`).
    pub const FIELD_HEAT_STABLE: u8 = 0x10;
    /// `field14` bits 3:0: gas range index.
    pub const FIELD_GAS_RANGE: u8 = 0x0F;

    /// `res_heat0`: heater resistance for gas profile 0.
    pub const RES_HEAT0: u8 = 0x5A;
    /// `gas_wait0`: heater duration for gas profile 0.
    pub const GAS_WAIT0: u8 = 0x64;

    /// `ctrl_gas_0`: heater on/off, bit 3.
    pub const CTRL_GAS_0: u8 = 0x70;
    /// `ctrl_gas_1`: `run_gas` (bit 4) and `nb_conv` (bits 3:0).
    pub const CTRL_GAS_1: u8 = 0x71;
    /// `ctrl_hum`: humidity oversampling, bits 2:0.
    pub const CTRL_HUM: u8 = 0x72;
    /// `ctrl_meas`: temperature/pressure oversampling and power mode.
    pub const CTRL_MEAS: u8 = 0x74;
    /// `config`: IIR filter (bits 4:2) and SPI mode.
    pub const CONFIG: u8 = 0x75;
    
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
    /// Length of one measurement field.
    pub const FIELD_LEN: usize = 17;
}

/// Soft reset command written to [`regs::SOFT_RESET`].
pub const SOFT_RESET_COMMAND: u8 = 0xB6;

/***********************************************************************/
/* LOCAL CONSTANTS                                                     */
/***********************************************************************/

/***********************************************************************/
/* GLOBAL VARIABLES                                                    */
/***********************************************************************/

/***********************************************************************/
/* LOCAL VARIABLES                                                     */
/***********************************************************************/

/***********************************************************************/
/* GLOBAL FUNCTIONS                                                    */
/***********************************************************************/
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

    /// Perform a single forced-mode measurement.
    ///
    /// Triggers one conversion and polls the measurement field for the new-data
    /// flag, sleeping 1 ms between polls. The `delay` is borrowed exactly like
    /// [`bme280::reset`](https://docs.rs/edrv-bme280) borrows its delay. Returns
    /// [`Error::Timeout`] if no new data appears within the polling limit
    /// (roughly one second, which is far longer than the 150 ms gas heater plus
    /// a TPH conversion).
    ///
    /// [`Error::NotCalibrated`] is returned if [`BME680::init`] has not run (or
    /// [`BME680::reset`] has run since).
    pub async fn measure(&mut self, delay: u64) -> Result<Measurements, Error<I2C::Error>> {
        /// Number of 1 ms polls before giving up.
        const POLL_LIMIT: u32 = 1000;

        if !self.calibrated {
            return Err(Error::NotCalibrated);
        }

        // The heater profile can be changed between measurements, so re-apply it
        // while the part is still in sleep mode.
        // self.write_heater_config().await?;

        // Trigger a single forced-mode conversion.
        let ctrl_meas = self.read_reg(regs::CTRL_MEAS).await?;
        self.write_reg(regs::CTRL_MEAS, (ctrl_meas & !0x03) | 0x01).await?;

        let mut polls = 0;
        while self.read_reg(regs::FIELD0).await? & regs::FIELD_NEW_DATA == 0 {
            polls += 1;
            if polls >= POLL_LIMIT {
                return Err(Error::Timeout);
            }
            Timer::after_millis(delay).await;
        }

        let mut field = [0u8; regs::FIELD_LEN];
        self.read_regs(regs::FIELD0, &mut field).await?;

        Ok(compensate_field(&self.calib, &field))
    }

    /// Read one register.
    pub async fn read_reg(&mut self, reg: u8) -> Result<u8, Error<I2C::Error>> {
        let mut buf = [0u8; 1];
        self.i2c.write_read(self.addr, &[reg], &mut buf).await?;
        Ok(buf[0])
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

/***********************************************************************/
/* LOCAL FUNCTION PROTOTYPES                                           */
/***********************************************************************/

/// Decode a raw measurement field and compensate every channel.
fn compensate_field(calib: &CalibrationData, field: &[u8; regs::FIELD_LEN]) -> Measurements {
    // let raw_pressure = ((field[2] as u32) << 12) | ((field[3] as u32) << 4) | ((field[4] as u32) >> 4);
    let raw_temperature = ((field[5] as u32) << 12) | ((field[6] as u32) << 4) | ((field[7] as u32) >> 4);
    // let raw_humidity = ((field[8] as u16) << 8) | (field[9] as u16);
    // let raw_gas_resistance = ((field[13] as u16) << 2) | ((field[14] as u16) >> 6);
    // let gas_range = field[14] & regs::FIELD_GAS_RANGE;

    let (_, temperature) = calc_temperature(raw_temperature, calib);
    // let (t_fine, temperature) = calc_temperature(raw_temperature, calib);
    // let pressure = calc_pressure(raw_pressure, t_fine, calib);
    // let humidity = calc_humidity(raw_humidity, t_fine, calib);
    // let gas_resistance = calc_gas_resistance(raw_gas_resistance, gas_range, calib);

    Measurements {
        raw_temperature,
        // raw_pressure,
        // raw_humidity,
        // raw_gas_resistance,
        // gas_range,
        temperature,
        // pressure,
        // humidity,
        // gas_resistance,
        // gas_valid: field[14] & regs::FIELD_GAS_VALID != 0,
        // heat_stable: field[14] & regs::FIELD_HEAT_STABLE != 0,
    }
}

/// Bosch `calc_temperature`. Returns `(t_fine, temperature)` where the
/// temperature is in hundredths of a degree Celsius and `t_fine` is the
/// intermediate used by pressure and humidity.
#[inline]
fn calc_temperature(adc_temp: u32, calib: &CalibrationData) -> (i32, i32) {
    let var1 = ((adc_temp as i32 >> 3) - ((calib.par_t1 as i32) << 1)) as i64;
    let var2 = (var1 * (calib.par_t2 as i64)) >> 11;
    let var3 = ((var1 >> 1) * (var1 >> 1)) >> 12;
    let var3 = (var3 * ((calib.par_t3 as i64) << 4)) >> 14;

    let t_fine = (var2 + var3) as i32;
    let temperature = ((t_fine * 5) + 128) >> 8;

    (t_fine, temperature)
}