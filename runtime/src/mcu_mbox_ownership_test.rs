// Licensed under the Apache-2.0 license

use crate::Drivers;
use caliptra_drivers::{AxiAddr, CaliptraResult};
use caliptra_error::CaliptraError;
use caliptra_registers::soc_ifc::SocIfcReg;

pub(crate) const COMMAND: u32 = 0x4f57_4e48; // OWNH
const HOLDING: u32 = 0x484f_4c44;
const RESUME: u32 = 0x5253_4d00;
const SRAM_WORDS: usize = 4096;

pub(crate) fn execute(drivers: &mut Drivers, bytes: &[u8]) -> CaliptraResult<usize> {
    drivers.ensure_pl0()?;
    if !drivers.soc_ifc.subsystem_mode() || bytes.len() != 12 {
        return Err(CaliptraError::RUNTIME_MAILBOX_INVALID_PARAMS);
    }
    let mailbox = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
    let pattern = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
    if mailbox > 1 {
        return Err(CaliptraError::RUNTIME_MAILBOX_INVALID_PARAMS);
    }
    let base = AxiAddr::from(drivers.soc_ifc.mci_base_addr());
    let sram = base + (0x400000 + mailbox as usize * 0x400000);
    let csr = base + (0x600000 + mailbox as usize * 0x400000);
    let mut soc = unsafe { SocIfcReg::new() };
    let core_user = soc.regs().ss_caliptra_dma_axi_user().read();
    if (drivers.dma.read_dword(csr + 36u32) >> 2) & 3 != 3
        || drivers.dma.read_dword(csr + 8u32) != core_user
        || drivers.dma.read_dword(csr + 12u32) != 1
    {
        return Err(CaliptraError::RUNTIME_MAILBOX_INVALID_PARAMS);
    }

    let check_pattern = || -> CaliptraResult<()> {
        let mut chunk = [0u32; 64];
        for offset in (0..SRAM_WORDS).step_by(chunk.len()) {
            drivers.dma.read_buffer(sram + offset * 4, &mut chunk);
            for (index, word) in chunk.iter().enumerate() {
                if *word != pattern ^ (offset + index) as u32 {
                    return Err(CaliptraError::RUNTIME_MAILBOX_INVALID_PARAMS);
                }
            }
        }
        Ok(())
    };
    let result = (|| -> CaliptraResult<()> {
        check_pattern()?;
        // Output wire 0 carries UART; wire 1 is reserved by this test image.
        soc.regs_mut()
            .cptra_generic_output_wires()
            .at(1)
            .write(|_| HOLDING | mailbox);
        let resumed =
            (0..100_000).any(|_| drivers.dma.read_dword(base + 0x408u32) == RESUME | mailbox);
        if !resumed {
            return Err(CaliptraError::RUNTIME_MAILBOX_INVALID_PARAMS);
        }
        check_pattern()?;
        for index in 0..SRAM_WORDS {
            drivers
                .dma
                .write_dword(sram + index * 4, !pattern ^ index as u32);
        }
        Ok(())
    })();
    // Always return the SRAM on a timed-out or failed test, too.
    drivers
        .dma
        .write_dword(csr + 28u32, if result.is_ok() { 2 } else { 3 });
    soc.regs_mut()
        .cptra_generic_output_wires()
        .at(1)
        .write(|_| 0);
    result?;
    if (drivers.dma.read_dword(csr + 36u32) >> 2) & 3 != 2 || drivers.dma.read_dword(sram) != 0 {
        return Err(CaliptraError::RUNTIME_MAILBOX_INVALID_PARAMS);
    }
    Ok(0)
}
