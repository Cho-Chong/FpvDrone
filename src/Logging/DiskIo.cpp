#include "Logging/FatFsDisk.h"

#include <cstdint>

#include "Interfaces/IBlockDevice.h"

extern "C" {
#include <ff.h>
#include <diskio.h>
}

namespace Drone::DiskIo
{

namespace
{
IBlockDevice* g_block_device = nullptr;
}

void RegisterBlockDevice(IBlockDevice* device) noexcept
{
    g_block_device = device;
}

} // namespace Drone::DiskIo

extern "C" {

DSTATUS disk_status(BYTE pdrv)
{
    if (pdrv != 0 || Drone::DiskIo::g_block_device == nullptr)
    {
        return STA_NOINIT;
    }
    return Drone::DiskIo::g_block_device->IsInitialized() ? 0 : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    if (pdrv != 0 || Drone::DiskIo::g_block_device == nullptr)
    {
        return STA_NOINIT;
    }
    return Drone::DiskIo::g_block_device->Init() ? 0 : STA_NOINIT;
}

DRESULT disk_read(BYTE pdrv, BYTE* buff, LBA_t sector, UINT count)
{
    if (pdrv != 0 || buff == nullptr || count == 0 || Drone::DiskIo::g_block_device == nullptr)
    {
        return RES_PARERR;
    }
    if (!Drone::DiskIo::g_block_device->IsInitialized())
    {
        return RES_NOTRDY;
    }
    return Drone::DiskIo::g_block_device->ReadSectors(
               buff,
               static_cast<std::uint32_t>(sector),
               static_cast<std::uint32_t>(count))
               ? RES_OK
               : RES_ERROR;
}

DRESULT disk_write(BYTE pdrv, const BYTE* buff, LBA_t sector, UINT count)
{
    if (pdrv != 0 || buff == nullptr || count == 0 || Drone::DiskIo::g_block_device == nullptr)
    {
        return RES_PARERR;
    }
    if (!Drone::DiskIo::g_block_device->IsInitialized())
    {
        return RES_NOTRDY;
    }
    return Drone::DiskIo::g_block_device->WriteSectors(
               buff,
               static_cast<std::uint32_t>(sector),
               static_cast<std::uint32_t>(count))
               ? RES_OK
               : RES_ERROR;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void* buff)
{
    if (pdrv != 0 || Drone::DiskIo::g_block_device == nullptr)
    {
        return RES_PARERR;
    }
    if (!Drone::DiskIo::g_block_device->IsInitialized())
    {
        return RES_NOTRDY;
    }

    switch (cmd)
    {
        case CTRL_SYNC:
            return Drone::DiskIo::g_block_device->Sync() ? RES_OK : RES_ERROR;
        case GET_SECTOR_SIZE:
            if (buff != nullptr)
            {
                *static_cast<WORD*>(buff) = 512U;
            }
            return RES_OK;
        case GET_BLOCK_SIZE:
            if (buff != nullptr)
            {
                *static_cast<DWORD*>(buff) = 1U;
            }
            return RES_OK;
        default:
            return RES_PARERR;
    }
}

} // extern "C"
