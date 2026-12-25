/* FatFs low-level disk I/O bridge -> Drone::SdCardSpi (SPI3 + DMA1) */

#include "Drivers/SdCardSpi.h"

extern "C" {
#include "ff.h"
#include "diskio.h"

DSTATUS disk_status(BYTE pdrv)
{
    if (pdrv != 0U)
    {
        return STA_NOINIT;
    }
    return Drone::SdCardSpi::Instance().IsInitialized() ? 0U : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    if (pdrv != 0U)
    {
        return STA_NOINIT;
    }
    return Drone::SdCardSpi::Instance().Init() ? 0U : STA_NOINIT;
}

DRESULT disk_read(BYTE pdrv, BYTE* buff, LBA_t sector, UINT count)
{
    if (pdrv != 0U || count == 0U)
    {
        return RES_PARERR;
    }
    if (!Drone::SdCardSpi::Instance().IsInitialized())
    {
        return RES_NOTRDY;
    }
    return Drone::SdCardSpi::Instance().ReadSectors(buff, static_cast<std::uint32_t>(sector), count)
               ? RES_OK
               : RES_ERROR;
}

DRESULT disk_write(BYTE pdrv, const BYTE* buff, LBA_t sector, UINT count)
{
    if (pdrv != 0U || count == 0U)
    {
        return RES_PARERR;
    }
    if (!Drone::SdCardSpi::Instance().IsInitialized())
    {
        return RES_NOTRDY;
    }
    return Drone::SdCardSpi::Instance().WriteSectors(buff, static_cast<std::uint32_t>(sector), count)
               ? RES_OK
               : RES_ERROR;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void* buff)
{
    if (pdrv != 0U)
    {
        return RES_PARERR;
    }
    if (!Drone::SdCardSpi::Instance().IsInitialized())
    {
        return RES_NOTRDY;
    }

    switch (cmd)
    {
        case CTRL_SYNC:
            return Drone::SdCardSpi::Instance().Sync() ? RES_OK : RES_ERROR;
        case GET_SECTOR_SIZE:
            *static_cast<WORD*>(buff) = 512U;
            return RES_OK;
        case GET_BLOCK_SIZE:
            *static_cast<DWORD*>(buff) = 1U;
            return RES_OK;
        default:
            return RES_PARERR;
    }
}

} // extern "C"
