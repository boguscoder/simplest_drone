use crate::{
    baro,
    consts::*,
    device::I2cPeripheral,
    imu,
    led::{LED_STATE, SysState, led_task},
    rc, usb,
};

#[cfg(feature = "telemetry")]
use crate::blackbox;
use bmp5xx::{
    Bmp5xx,
    iir::{Filter, Iir},
    normal::OutputDataRate,
    osr::Oversampling,
};
use embassy_dshot::{DshotPioTrait, DshotSpeed, rp::DshotPio};
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_executor::{Executor, Spawner};
use embassy_rp::{
    config::Config,
    i2c,
    multicore::Stack,
    peripherals::PIO1,
    pio::{Common, Pio},
    pio_programs::ws2812::{Grb, PioWs2812, PioWs2812Program},
    uart::{self, DataBits, Parity, StopBits, UartRx},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use embassy_time::Delay;
use icm20948_async::{
    AccDlp, AccRange, AccUnit, BusI2c, GyrDlp, GyrRange, GyrUnit, Icm20948, IcmBuilder,
};
use static_cell::StaticCell;

pub type I2cHw = i2c::I2c<'static, I2cPeripheral, i2c::Async>;
pub type SharedI2cBus = Mutex<CriticalSectionRawMutex, I2cHw>;
pub type SharedI2cDevice = I2cDevice<'static, CriticalSectionRawMutex, I2cHw>;
pub type ImuReader = Icm20948<BusI2c<SharedI2cDevice>, icm20948_async::MagEnabled>;
pub type BaroReader = Bmp5xx<SharedI2cDevice, Delay>;
pub type UartReader = UartRx<'static, uart::Async>;
pub type NeoWs = PioWs2812<'static, PIO1, 0, 1, Grb>;

pub async fn connect(spawner: Spawner) -> impl DshotPioTrait<4> {
    let peripherals = embassy_rp::init(Config::default());

    let device = crate::device::Device::new(peripherals);

    spawner.spawn(usb::usb_setup(device.usb).unwrap());
    #[cfg(feature = "telemetry")]
    {
        let mut flash = embassy_rp::flash::Flash::new(
            device.flash.peri,
            device.flash.dma,
            crate::device::Irqs,
        );
        blackbox::load_config(&mut flash).await;
        spawner.spawn(
            blackbox::flash_logger_task(blackbox::FlashLogger::new(flash))
                .unwrap(),
        );
    }

    // RC via SBUS setup //
    log::info!("// RC via SBUS setup //");

    let mut sbus_uart_config = uart::Config::default();
    sbus_uart_config.baudrate = SBUS_BAUD;
    sbus_uart_config.data_bits = DataBits::DataBits8;
    sbus_uart_config.stop_bits = StopBits::STOP2;
    sbus_uart_config.parity = Parity::ParityEven;
    sbus_uart_config.invert_rx = true;

    let uart_rx = embassy_rp::uart::UartRx::new(
        device.rc.uart,
        device.rc.rx,
        crate::device::Irqs,
        device.rc.dma,
        sbus_uart_config,
    );
    spawner.spawn(rc::rc_task(uart_rx).unwrap());

    // IMU via UART setup //
    log::info!("// IMU via UART setup //");

    let mut i2c_config = i2c::Config::default();
    i2c_config.frequency = I2C_FREQ;

    let raw_i2c = i2c::I2c::new_async(
        device.imu.i2c,
        device.imu.scl,
        device.imu.sda,
        crate::device::Irqs,
        i2c_config,
    );

    static I2C_BUS: StaticCell<SharedI2cBus> = StaticCell::new();

    let i2c_bus = I2C_BUS.init(Mutex::new(raw_i2c));
    let icm_i2c = I2cDevice::new(i2c_bus);

    let imu_result = IcmBuilder::new_i2c(icm_i2c, Delay)
        .gyr_range(GyrRange::Dps2000)
        .gyr_unit(GyrUnit::Rps)
        .gyr_dlp(GyrDlp::Hz51)
        .acc_range(AccRange::Gs8)
        .acc_unit(AccUnit::Mpss)
        .acc_dlp(AccDlp::Hz50)
        .set_address(IMU_I2C_ADDR)
        .initialize_9dof()
        .await;

    let mut baro = Bmp5xx::new(I2cDevice::new(i2c_bus), Delay, BARO_I2C_ADDR);
    let baro_result = async {
        baro.init().await?;
        baro.osr_temp(Oversampling::X1);
        baro.osr_pres(Oversampling::X8);
        baro.iir(
            Iir::default()
                .enable(true)
                .temp(Filter::Bypass)
                .pres(Filter::Coeff1),
        )
        .await?;
        baro.start_normal(true, OutputDataRate::Hz050).await?;
        Ok::<_, bmp5xx::error::Error>(baro)
    }
    .await;

    static CORE_EXECUTOR: StaticCell<Executor> = StaticCell::new();
    static CORE_STACK: StaticCell<Stack<16384>> = StaticCell::new();
    static NEO_COMMON: StaticCell<Common<'static, PIO1>> = StaticCell::new();
    static NEO_PRG: StaticCell<PioWs2812Program<'static, PIO1>> = StaticCell::new();

    let Pio { common, sm0, .. } = Pio::new(device.neo.pio, crate::device::Irqs);
    let common = NEO_COMMON.init(common);
    let program = NEO_PRG.init(PioWs2812Program::new(&mut *common));
    let ws: NeoWs = PioWs2812::new(
        &mut *common,
        sm0,
        device.neo.dma,
        crate::device::Irqs,
        device.neo.pin,
        &*program,
    );

    let imu_ok = imu_result.is_ok();
    let baro_ok = baro_result.is_ok();

    if !imu_ok {
        log::error!("Failed to initialize IMU");
    }
    if !baro_ok {
        log::error!("Failed to initialize Barometer");
    }
    if !imu_ok || !baro_ok {
        LED_STATE.sender().send(SysState::Fail);
    }

    embassy_rp::multicore::spawn_core1(device.core1, CORE_STACK.init(Stack::new()), move || {
        let executor = CORE_EXECUTOR.init(Executor::new());
        executor.run(|spawner| {
            if let Ok(imu) = imu_result {
                spawner.spawn(imu::imu_task(imu).unwrap());
            }
            if let Ok(baro) = baro_result {
                spawner.spawn(baro::baro_task(baro).unwrap());
            }
        })
    });

    spawner.spawn(led_task(ws).unwrap());

    // Motors via DSHOT setup //
    log::info!("// Motors via DSHOT setup //");

    #[rustfmt::skip]
    let dshot = DshotPio::<4, _>::new(
        device.motors.pio,
        crate::device::Irqs,
        /* Place          My x-ed solder       ECS marks    'X' in PX4 */
        /* Front Right */ device.motors.m1, // M4           M1
        /* Back Left   */ device.motors.m4, // M1           M2
        /* Front Left  */ device.motors.m3, // M2           M3
        /* Back Right  */ device.motors.m2, // M3           M4
        DshotSpeed::DShot600,
    );

    dshot
}
