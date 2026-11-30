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
    /// Compensated temperature in hundredths of a degree Celsius.
    pub temperature: i32,

    raw_humidity: u16,
    /// Compensated relative humidity in thousandths of a percent.
    pub humidity: u32,

    raw_pressure: u32,
    /// Compensated pressure in pascal.
    pub pressure: u32,
}

impl Measurements {
    /// Compensated temperature in degrees Celsius.
    pub fn temperature_celsius(&self) -> f32 {
        self.temperature as f32 / 100.0
    }

    /// Raw 20-bit temperature ADC value.
    pub fn raw_temperature(&self) -> u32 {
        self.raw_temperature
    }


    /// Compensated relative humidity in percent.
    pub fn humidity_percent(&self) -> f32 {
        self.humidity as f32 / 1000.0
    }

    /// Raw 16-bit humidity ADC value.
    pub fn raw_humidity(&self) -> u16 {
        self.raw_humidity
    }


    /// Compensated pressure in pascal.
    pub fn pressure_pa(&self) -> u32 {
        self.pressure
    }

    /// Compensated pressure in hectopascal.
    pub fn pressure_hpa(&self) -> f32 {
        self.pressure as f32 / 100.0
    }

    /// Raw 20-bit pressure ADC value.
    pub fn raw_pressure(&self) -> u32 {
        self.raw_pressure
    }
}

/// Errors returned by the BME690 driver.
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

/// Calibration coefficients of the BME690 (datasheet Tables 13–16).
///
/// All fields are public so that a calibration image read elsewhere can be fed
/// to the compensation functions, but normal use only requires [`BME690::init`]
/// to read them from the device.
#[derive(Debug,Default, Clone, Copy)]
pub struct CalibrationData {
    pub par_t1: u16, pub par_t2: u16, pub par_t3: i8,

    pub par_p1: u16, pub par_p2: u16, pub par_p3: i8, pub par_p4: i8,
    pub par_p5: u16, pub par_p6: u16, pub par_p7: i8, pub par_p8: i8,
    pub par_p9: i16, pub par_p10: i8, pub par_p11: i8,

    pub par_h1: u16, pub par_h2: i8, pub par_h3: i8,
    pub par_h4: i8,  pub par_h5: u16, pub par_h6: u8,
    
    pub par_g1: i8,  pub par_g2: i16, pub par_g3: i8,
    pub res_heat_range: u8, pub res_heat_val: i8,
}

impl CalibrationData {
    /// Placeholder used until `init` reads the real values from the device.
    pub fn new() -> Self {
        Self::default()
    }

    /// Decodes the three calibration blocks of the BME690.
    ///
    /// `raw` is the concatenation of block 1 (`0x8A..=0xA0`), block 2
    /// (`0xE1..=0xEE`) and block 3 (`0x00..=0x04`).
    fn from_raw(raw: &[u8; regs::CALIBRATION_LEN]) -> Self {
        Self {
            // Temperature (Table 13)
            par_t1: u16::from_le_bytes([raw[31], raw[32]]), // 0xE9 / 0xEA
            par_t2: u16::from_le_bytes([raw[0], raw[1]]),   // 0x8A / 0x8B
            par_t3: raw[2] as i8,                           // 0x8C

            // Pressure (Table 14)
            par_p1: u16::from_le_bytes([raw[10], raw[11]]), // 0x94 / 0x95
            par_p2: u16::from_le_bytes([raw[12], raw[13]]), // 0x96 / 0x97
            par_p3: raw[14] as i8,                          // 0x98
            par_p4: raw[15] as i8,                          // 0x99
            par_p5: u16::from_le_bytes([raw[4], raw[5]]),   // 0x8E / 0x8F
            par_p6: u16::from_le_bytes([raw[6], raw[7]]),   // 0x90 / 0x91
            par_p7: raw[8] as i8,                           // 0x92
            par_p8: raw[9] as i8,                           // 0x93
            par_p9: i16::from_le_bytes([raw[18], raw[19]]), // 0x9C / 0x9D
            par_p10: raw[20] as i8,                         // 0x9E
            par_p11: raw[21] as i8,                         // 0x9F

            // Humidity (Table 15)
            // par_h1: low nibble of 0xE2 (LSB) and all of 0xE3 (MSB)
            par_h1: ((raw[25] as u16) << 4) | (raw[24] as u16 & 0x0F),
            par_h2: raw[26] as i8,                          // 0xE4
            par_h3: raw[28] as i8,                          // 0xE6
            par_h4: raw[27] as i8,                          // 0xE5
            // par_h5: high nibble of 0xE2 (LSB) and all of 0xE1 (MSB)
            par_h5: ((raw[23] as u16) << 4) | (raw[24] as u16 >> 4),
            par_h6: raw[29],                                // 0xE7

            // Gas heater (Table 16)
            par_g1: raw[35] as i8,                          // 0xED
            par_g2: i16::from_le_bytes([raw[33], raw[34]]), // 0xEB / 0xEC
            par_g3: raw[36] as i8,                          // 0xEE
            res_heat_range: (raw[39] >> 4) & 0x03,          // 0x02 <5:4>
            res_heat_val: raw[37] as i8,                    // 0x00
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
    /// `Chip_Id` register address (I2C). Expected content: [`super::CHIP_ID`].
    pub const CHIP_ID: u8 = 0xD0;

    /// `Variant_Id` register address (I2C). Expected content: [`super::VARIANT_ID`].
    pub const VARIANT_ID: u8 = 0xF0;

    /// `res_heat_val`: heater resistance correction, start of calibration block 3.
    pub const RES_HEAT_VAL: u8 = 0x00;

    /// `field0`: start of the 17-byte measurement field.
    pub const FIELD0: u8 = 0x1D;
    /// `field0` bit 7: a new measurement is ready.
    pub const FIELD_NEW_DATA: u8 = 0x80;

    /// `ctrl_hum`: humidity oversampling (`osrs_h<2:0>`).
    pub const CTRL_HUM: u8 = 0x72;
    /// `ctrl_meas`: temperature/pressure oversampling and power mode.
    pub const CTRL_MEAS: u8 = 0x74;

    /// Start of calibration block 1 (`0x8A..=0xA0`).
    pub const COEFF1: u8 = 0x8A;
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

/// `ctrl_hum`: humidity oversampling x1 (datasheet section 3.5.1).
const CTRL_HUM_DEFAULT: u8 = 0b001;
/// `ctrl_meas`: temperature x2 (`osrs_t = 010`), pressure x16 (`osrs_p = 101`),
/// sleep mode (`mode = 00`).
const CTRL_MEAS_DEFAULT: u8 = (0b010 << 5) | (0b101 << 2);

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
        info!("Read CHIP_ID");
        // To read a register, we need to do a write_read, i.e., first write
        // the address of the register we want to read and then read from the bus.
        let chip_id = self.read_reg(regs::CHIP_ID).await.unwrap();
        defmt::assert_eq!(chip_id, CHIP_ID, "Chip ID should match");

        info!("Read VARIANT_ID");
        let variant_id = self.read_reg(regs::VARIANT_ID).await.unwrap();
        defmt::assert_eq!(variant_id, VARIANT_ID, "Variant ID should match");

        info!("CHIP_ID and VARIANT_ID match!");

        self.read_calibration().await.unwrap();
        info!("Calibrated: {}", self.calibrated);

        // Without oversampling every channel is skipped and the data registers
        // only contain 0x80000 / 0x8000. Set osrs_h first, then osrs_t/osrs_p,
        // in one write transaction (datasheet section 3.5.1).
        self.i2c
            .write(
                self.addr,
                &[regs::CTRL_HUM, CTRL_HUM_DEFAULT, regs::CTRL_MEAS, CTRL_MEAS_DEFAULT],
            )
            .await
            .unwrap();
    }

    /// Soft reset the sensor and wait for it to come back.
    ///
    /// Writes `0xB6` to register `0xE0` and waits 10 ms, which is Bosch's
    /// reset period (10000 microseconds). The calibration data is kept,
    /// but the driver is marked uncalibrated so the next [`BME690::measure`]
    /// fails with [`Error::NotCalibrated`] until `init` runs again.
    pub async fn reset(&mut self, mut delay: impl DelayNs) -> Result<(), Error<I2C::Error>> {
        self.write_reg(regs::SOFT_RESET, SOFT_RESET_COMMAND).await?;

        delay.delay_ms(10).await;

        self.calibrated = false;

        Ok(())
    }

    /// Read and store the calibration data. Also called by [`BME690::init`].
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
    /// [`Error::NotCalibrated`] is returned if [`BME690::init`] has not run (or
    /// [`BME690::reset`] has run since).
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
            Timer::after_millis(delay.max(1)).await;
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
    let raw_pressure = ((field[2] as u32) << 12) | ((field[3] as u32) << 4) | ((field[4] as u32) >> 4);
    let raw_temperature = ((field[5] as u32) << 12) | ((field[6] as u32) << 4) | ((field[7] as u32) >> 4);
    let raw_humidity = ((field[8] as u16) << 8) | (field[9] as u16);

    let (t_lin, temperature) = calc_temperature(raw_temperature, calib);
    let pressure = calc_pressure(raw_pressure, t_lin, calib);
    let humidity = calc_humidity(raw_humidity, temperature, calib);

    Measurements {
        raw_temperature,
        raw_pressure,
        raw_humidity,
        temperature,
        pressure,
        humidity,
    }
}

/// BME690 temperature compensation (datasheet section 3.6.1, integer variant).
///
/// Returns `(t_lin, temperature)`: `t_lin` is the linearised temperature in
/// 1/65536 °C that the pressure compensation needs, `temperature` is in
/// hundredths of a degree Celsius. All intermediates fit in `i64` for every
/// possible input, so no overflow handling is needed.
#[inline]
fn calc_temperature(adc_temp: u32, calib: &CalibrationData) -> (i64, i32) {
    let temp_adc = i64::from(adc_temp) << 4;
    let partial_data1 = temp_adc - 256 * i64::from(calib.par_t1);
    let partial_data2 = partial_data1 * i64::from(calib.par_t2);
    let partial_data3 = partial_data1 * partial_data1;
    let partial_data4 = partial_data3 * i64::from(calib.par_t3);
    let partial_data5 = partial_data2 * 262_144 + partial_data4;
    let t_lin = partial_data5 / 4_294_967_296;
    let temperature = (t_lin * 25 / 16_384) as i32;

    (t_lin, temperature)
}

/// BME690 pressure compensation (datasheet section 3.6.2, integer variant).
/// Returns pressure in pascal.
///
/// The datasheet's result is in 1/100 Pa; it is rounded to whole pascal here.
/// `wrapping_*` keeps the C semantics on garbage input instead of panicking in
/// a debug build.
#[inline]
fn calc_pressure(adc_pres: u32, t_lin: i64, calib: &CalibrationData) -> u32 {
    let press_adc = i64::from(adc_pres) << 4;
    let par_p1 = i64::from(calib.par_p1);
    let par_p2 = i64::from(calib.par_p2);
    let par_p3 = i64::from(calib.par_p3);
    let par_p4 = i64::from(calib.par_p4);
    let par_p5 = i64::from(calib.par_p5);
    let par_p6 = i64::from(calib.par_p6);
    let par_p7 = i64::from(calib.par_p7);
    let par_p8 = i64::from(calib.par_p8);
    let par_p9 = i64::from(calib.par_p9);
    let par_p10 = i64::from(calib.par_p10);
    let par_p11 = i64::from(calib.par_p11);

    // Offset
    let partial_data1 = t_lin.wrapping_mul(t_lin);
    let partial_data2 = partial_data1 >> 6;
    let partial_data3 = partial_data2.wrapping_mul(t_lin) >> 8;
    let partial_data4 = par_p4.wrapping_mul(partial_data3) >> 5;
    let partial_data5 = par_p3.wrapping_mul(partial_data1) << 4;
    let partial_data6 = par_p2.wrapping_mul(t_lin) << 22;
    let offset = (par_p1 << 47)
        .wrapping_add(partial_data4)
        .wrapping_add(partial_data5)
        .wrapping_add(partial_data6);

    // Sensitivity
    let partial_data2 = par_p8.wrapping_mul(partial_data3) >> 5;
    let partial_data4 = par_p7.wrapping_mul(partial_data1) << 2;
    let partial_data5 = (par_p6 - 16_384).wrapping_mul(t_lin) << 21;
    let sensitivity = ((par_p5 - 16_384) << 46)
        .wrapping_add(partial_data2)
        .wrapping_add(partial_data4)
        .wrapping_add(partial_data5);

    // Combine. The datasheet writes `partial_data2 + par_p9<<16`, which C would
    // parse as `(partial_data2 + par_p9) << 16`; the floating-point formula
    // shows that `partial_data2 + (par_p9 << 16)` is meant.
    let partial_data1 = (sensitivity >> 24).wrapping_mul(press_adc);
    let partial_data2 = par_p10.wrapping_mul(t_lin);
    let partial_data3 = partial_data2.wrapping_add(par_p9 << 16);
    let partial_data4 = partial_data3.wrapping_mul(press_adc) >> 13;
    let partial_data5 = (press_adc.wrapping_mul(partial_data4 / 10) >> 9).wrapping_mul(10);
    let partial_data6 = press_adc.wrapping_mul(press_adc);
    let partial_data2 = par_p11.wrapping_mul(partial_data6) >> 16;
    let partial_data3 = partial_data2.wrapping_mul(press_adc) >> 7;
    let partial_data4 = (offset / 4)
        .wrapping_add(partial_data1)
        .wrapping_add(partial_data5)
        .wrapping_add(partial_data3);

    // The product exceeds i64 for normal pressures, hence the u64 cast as in C.
    let press_comp = (partial_data4 as u64).wrapping_mul(25) >> 40; // 1/100 Pa

    ((press_comp + 50) / 100) as u32
}

/// BME690 humidity compensation (datasheet section 3.6.3, integer variant).
/// Returns relative humidity in thousandths of a percent (`0..=100_000`).
///
/// `temperature` is the compensated temperature in hundredths of a degree.
/// Computed in `i64`: in `i32` the term `2_097_152 * par_h5` overflows as soon
/// as `par_h5` exceeds 1024.
#[inline]
fn calc_humidity(adc_hum: u16, temperature: i32, calib: &CalibrationData) -> u32 {
    let hum_adc = i64::from(adc_hum);
    let par_h1 = i64::from(calib.par_h1);
    let par_h2 = i64::from(calib.par_h2);
    let par_h3 = i64::from(calib.par_h3);
    let par_h4 = i64::from(calib.par_h4);
    let par_h5 = i64::from(calib.par_h5);
    let par_h6 = i64::from(calib.par_h6);

    let t_fine = ((i64::from(temperature) << 8) - 128) / 5;
    let mut var_h = t_fine - 76_800;

    var_h = (((hum_adc << 14) - (par_h1 << 20) - (par_h2 * var_h) + 16_384) >> 15)
        * (((((((var_h * par_h4) >> 10) * (((var_h * par_h3) >> 11) + 32_768)) >> 10)
            + 2_097_152)
            * par_h5
            + 8_192)
            >> 14);

    var_h -= ((((var_h >> 15) * (var_h >> 15)) >> 7) * par_h6) >> 4;

    // Q22.10 %RH, i.e. 1/1024 percent, at most 100 * 1024.
    let q22_10 = (var_h.clamp(0, 419_430_400) >> 12) as u32;

    // 1/1024 % -> 1/1000 %
    (q22_10 * 1000) >> 10
}
