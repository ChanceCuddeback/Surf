//! Keeps the calibration while the power is off.

use esp_bootloader_esp_idf::partitions::{
    DataPartitionSubType, Error, FlashStorage, PARTITION_TABLE_MAX_LEN, PartitionType,
    read_partition_table,
};
use motion::imu::Calibration;
use surf::{Sample, Sink};

/// Flash can only be erased in pieces of this size.
const SECTOR: u32 = 4096;

/// The first 4 kB of the flash partition that is called `nvs`.
///
/// Espressif's own software keeps settings there, such as network passwords, in a format of its own.
/// This program does not use that. If yours does, make another partition for the calibration.
pub struct Store {
    flash: FlashStorage<'static>,
}

impl Store {
    /// Uses the chip's flash.
    pub const fn new(flash: FlashStorage<'static>) -> Self {
        Self { flash }
    }

    /// What was saved, or `None` if there is nothing that makes sense.
    pub fn load(&mut self) -> Option<Calibration<f32>> {
        let mut bytes = [0; Calibration::BYTES];
        if let Err(error) = self.read(&mut bytes) {
            log::warn!("cannot read the calibration: {error:?}");
            return None;
        }
        Calibration::from_bytes(&bytes)
    }

    fn read(&mut self, bytes: &mut [u8]) -> Result<(), Error> {
        let mut table = [0; PARTITION_TABLE_MAX_LEN];
        read_partition_table(&mut self.flash, &mut table)?
            .find_partition(PartitionType::Data(DataPartitionSubType::Nvs))?
            .ok_or(Error::Invalid)?
            .as_flash_region(&mut self.flash)?
            .read(0, bytes)
    }

    /// This stops everything else for about 50 ms, because the program itself is in flash as well.
    fn save(&mut self, bytes: &[u8]) -> Result<(), Error> {
        let mut table = [0; PARTITION_TABLE_MAX_LEN];
        let partition = read_partition_table(&mut self.flash, &mut table)?
            .find_partition(PartitionType::Data(DataPartitionSubType::Nvs))?
            .ok_or(Error::Invalid)?;
        let mut region = partition.as_flash_region(&mut self.flash)?;
        region.erase(0, SECTOR)?;
        region.write(0, bytes)
    }
}

impl Sink<Sample<Calibration<f32>>> for Store {
    async fn put(&mut self, new: Sample<Calibration<f32>>) {
        match self.save(&new.value.to_bytes()) {
            Ok(()) => log::info!("calibration saved"),
            // It is used until the power goes off.
            Err(error) => log::warn!("calibration not saved: {error:?}"),
        }
    }
}
