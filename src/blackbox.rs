use crate::{
    consts::{
        BBOX_BUFFER_SIZE, BBOX_TELE_DIVISOR, FLASH_TELE_SIZE, FLASH_TOTAL_SIZE, TELE_FRAME_SIZE,
    },
    led::{LED_STATE, SysState},
    params,
    rc_data::RcData,
    switch::{SwitchWatch, SwitchingPolicy},
    telemetry::{BBOX_CHANNEL, TELE_MODE, USB_CHANNEL},
};
use drone_consts::{params::ParamId, telemetry::*};
use embassy_futures::select::{Either4, select4};
use embassy_rp::{
    flash::{Async, ERASE_SIZE, Flash, PAGE_SIZE},
    peripherals::FLASH,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use embedded_storage_async::nor_flash::NorFlash;
use portable_atomic::Ordering;

static FLUSH_STATE: SwitchWatch = SwitchWatch::new();
static RECORD_STATE: SwitchWatch = SwitchWatch::new();
pub static DUMP_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
pub static SAVE_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

const RECORD_DEFAULT_MODE: Mode = Mode::Attitude;

const CFG_MAGIC: [u8; 4] = *b"PRM1";
const CFG_OFFSET: u32 = (FLASH_TOTAL_SIZE - ERASE_SIZE) as u32;

pub struct FlushSwitch;

impl SwitchingPolicy for FlushSwitch {
    type UpdateContext = RcData;

    const NAME: &'static str = "BBOX_FLUSH";

    const STATE: &'static SwitchWatch = &FLUSH_STATE;

    #[inline(always)]
    fn want_on(rc: &RcData) -> bool {
        rc.bbox_flush() > 0.5
    }

    #[inline(always)]
    fn want_off(rc: &RcData) -> bool {
        !FlushSwitch::want_on(rc)
    }

    #[inline(always)]
    fn force_off(_rc: &RcData, _noop: ()) -> bool {
        false
    }
}

pub struct RecordSwitch;

impl SwitchingPolicy for RecordSwitch {
    type UpdateContext = RcData;

    const NAME: &'static str = "BBOX_RECORD";

    const STATE: &'static SwitchWatch = &RECORD_STATE;

    #[inline(always)]
    fn want_on(rc: &RcData) -> bool {
        rc.bbox_record() > 0.5
    }

    #[inline(always)]
    fn want_off(rc: &RcData) -> bool {
        !RecordSwitch::want_on(rc)
    }

    #[inline(always)]
    fn force_off(_rc: &RcData, _noop: ()) -> bool {
        false
    }
}

static mut RAM_BUFFER: [u8; BBOX_BUFFER_SIZE] = [0; BBOX_BUFFER_SIZE];

unsafe extern "C" {
    static __end_block_addr: u8;
}

pub struct FlashLogger<'d> {
    flash: Flash<'d, FLASH, Async, FLASH_TOTAL_SIZE>,
    flash_offset: usize,
    ram_buffer: &'static mut [u8],
    ram_cursor: usize,
}

impl<'d> FlashLogger<'d> {
    pub fn new(flash: Flash<'d, FLASH, Async, FLASH_TOTAL_SIZE>) -> Self {
        let flash_base = 0x10000000;
        let binary_end = unsafe { &__end_block_addr as *const u8 as usize };
        let flash_tele_start = ((binary_end - flash_base) + (ERASE_SIZE - 1)) & !(ERASE_SIZE - 1);
        Self {
            flash,
            flash_offset: flash_tele_start,
            ram_buffer: unsafe { &mut *core::ptr::addr_of_mut!(RAM_BUFFER) },
            ram_cursor: 0,
        }
    }

    pub async fn save_params(&mut self) {
        let values = params::values().await;
        let mut page = [0xFFu8; PAGE_SIZE];
        page[0..4].copy_from_slice(&CFG_MAGIC);
        page[4..8].copy_from_slice(&params::defaults_fingerprint().to_le_bytes());
        for (i, v) in values.iter().enumerate() {
            let o = 8 + i * 4;
            page[o..o + 4].copy_from_slice(&v.to_le_bytes());
        }

        let off = CFG_OFFSET;
        if let Err(e) = self.flash.erase(off, off + ERASE_SIZE as u32).await {
            log::error!("Config erase failed: {:?}", e);
            return;
        }
        if let Err(e) = self.flash.write(off, &page).await {
            log::error!("Config write failed: {:?}", e);
            return;
        }
        log::info!("Tuned params saved to flash");
    }

    pub fn clear_cache(&mut self) {
        self.ram_cursor = 0;
    }

    pub fn cache_frame(&mut self, frame: &[u8]) -> bool {
        let end = self.ram_cursor + frame.len();
        if end > self.ram_buffer.len() {
            return false;
        }

        self.ram_buffer[self.ram_cursor..end].copy_from_slice(frame);
        self.ram_cursor = end;
        true
    }

    pub async fn commit_to_flash(&mut self) {
        if self.ram_cursor == 0 {
            log::warn!("Nothing to flush to flash");
            return;
        }

        let bytes_to_write = self.ram_cursor;
        let data_flash_start = self.flash_offset + ERASE_SIZE;
        let total_sectors_needed =
            ERASE_SIZE + ((bytes_to_write + (ERASE_SIZE - 1)) & !(ERASE_SIZE - 1));
        let erase_end = self.flash_offset + total_sectors_needed;

        log::info!(
            "Committing {} bytes to flash. Erasing 0x{:X} to 0x{:X}",
            bytes_to_write,
            self.flash_offset,
            erase_end
        );

        if let Err(e) = self
            .flash
            .erase(self.flash_offset as u32, erase_end as u32)
            .await
        {
            log::error!("Flash erase failed: {:?}", e);
            return;
        }

        let chunks = self.ram_buffer[..bytes_to_write].chunks(PAGE_SIZE);
        let addresses = (data_flash_start..).step_by(PAGE_SIZE);

        for (chunk, write_addr) in chunks.zip(addresses) {
            let mut page_buf = [0xFF; PAGE_SIZE];
            page_buf[..chunk.len()].copy_from_slice(chunk);

            if let Err(e) = self.flash.write(write_addr as u32, &page_buf).await {
                log::error!("Flash write failed at offset 0x{:X}: {:?}", write_addr, e);
                break;
            }
        }

        let mut header_buf = [0u8; PAGE_SIZE];
        header_buf[0..4].copy_from_slice(b"BBOX");
        header_buf[4..8].copy_from_slice(&(bytes_to_write as u32).to_le_bytes());

        if let Err(e) = self
            .flash
            .write(self.flash_offset as u32, &header_buf)
            .await
        {
            log::error!("Failed to write flash header: {:?}", e);
            return;
        }

        log::info!("Flash commit complete! Saved {} bytes.", bytes_to_write);
    }

    pub async fn dump_to_channel(&mut self) {
        let mut read_buf = [0u8; PAGE_SIZE];

        if let Err(e) = self
            .flash
            .read(self.flash_offset as u32, &mut read_buf)
            .await
        {
            log::error!("Failed to read flash header: {:?}", e);
            return;
        }

        if &read_buf[0..4] != b"BBOX" {
            log::error!("No valid blackbox data found in flash (bad magic header).");
            return;
        }

        let total_bytes = u32::from_le_bytes(read_buf[4..8].try_into().unwrap()) as usize;
        if total_bytes == 0 || total_bytes > FLASH_TELE_SIZE {
            log::error!(
                "Invalid payload size found in flash header: {}",
                total_bytes
            );
            return;
        }

        log::info!(
            "Found valid blackbox log! Streaming {} bytes...",
            total_bytes
        );

        const READ_CHUNK_SIZE: usize = TELE_FRAME_SIZE * 6;
        let data_flash_start = self.flash_offset + ERASE_SIZE;
        let mut bytes_sent = 0usize;

        for offset in (0..total_bytes).step_by(READ_CHUNK_SIZE) {
            let current_addr = data_flash_start + offset;
            let chunk_size = (total_bytes - offset).min(READ_CHUNK_SIZE);
            let pad_len = (chunk_size + 3) & !3;

            match self
                .flash
                .read(current_addr as u32, &mut read_buf[..pad_len])
                .await
            {
                Ok(()) => {
                    let (frames, _) = read_buf[..chunk_size].as_chunks::<TELE_FRAME_SIZE>();
                    for frame_slice in frames {
                        let array_chunk: [u8; TELE_FRAME_SIZE] = *frame_slice;
                        USB_CHANNEL.send(array_chunk).await;
                        bytes_sent += TELE_FRAME_SIZE;
                    }
                }
                Err(e) => {
                    log::error!("Flash read FAILED at 0x{:X}: {:?}", current_addr, e);
                    break;
                }
            }
        }

        log::info!(
            "Dump complete! Sent {} bytes ({} frames) to USB.",
            bytes_sent,
            bytes_sent / TELE_FRAME_SIZE
        );
    }
}

pub async fn load_config(flash: &mut Flash<'_, FLASH, Async, FLASH_TOTAL_SIZE>) {
    let mut buf = [0xFFu8; PAGE_SIZE];
    if flash.read(CFG_OFFSET, &mut buf).await.is_err() {
        return;
    }
    if buf[0..4] != CFG_MAGIC {
        return;
    }
    let fingerprint = u32::from_le_bytes(buf[4..8].try_into().unwrap());
    if fingerprint != params::defaults_fingerprint() {
        log::info!("Config sector from different firmware defaults — using built-in defaults");
        return;
    }
    let mut values = [0f32; ParamId::COUNT];
    for (i, v) in values.iter_mut().enumerate() {
        let o = 8 + i * 4;
        *v = f32::from_le_bytes(buf[o..o + 4].try_into().unwrap());
    }
    params::load_values(values).await;
    log::info!("Loaded tuned params from flash");
}

#[embassy_executor::task]
pub async fn flash_logger_task(mut logger: FlashLogger<'static>) {
    let receiver = BBOX_CHANNEL.receiver();
    let mut record = RecordSwitch::subscriber();
    let mut flush = FlushSwitch::subscriber();

    loop {
        match select4(
            record.wait_on(),
            DUMP_SIGNAL.wait(),
            flush.wait_on(),
            SAVE_SIGNAL.wait(),
        )
        .await
        {
            Either4::First(()) => {
                DUMP_SIGNAL.try_take();

                logger.clear_cache();

                let mode = match TELE_MODE.compare_exchange(
                    Mode::None as u8,
                    RECORD_DEFAULT_MODE as u8,
                    Ordering::Acquire,
                    Ordering::Relaxed,
                ) {
                    Ok(_) => RECORD_DEFAULT_MODE,
                    Err(cur) => Mode::try_from(cur).unwrap_or(RECORD_DEFAULT_MODE),
                };

                log::info!("Recording {:?} to ring buffer in RAM", mode);

                let mut frame_count = 0;

                while record.is_on() {
                    let frame = receiver.receive().await;
                    if frame_count % BBOX_TELE_DIVISOR == 0 && !logger.cache_frame(&frame) {
                        log::info!("Stopped recording, disarmed or out of memory");
                        break;
                    }
                    frame_count += 1;
                }
            }
            Either4::Second(()) => {
                LED_STATE.sender().send(SysState::Flashing);
                logger.dump_to_channel().await;
                LED_STATE.sender().send(SysState::Ready);
            }
            Either4::Third(()) => {
                LED_STATE.sender().send(SysState::Flashing);
                logger.commit_to_flash().await;
                LED_STATE.sender().send(SysState::Ready);
            }
            Either4::Fourth(()) => {
                SAVE_SIGNAL.try_take();
                logger.save_params().await;
            }
        }
    }
}
