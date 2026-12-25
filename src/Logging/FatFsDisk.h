#pragma once

namespace Drone
{

class IBlockDevice;

namespace DiskIo
{

// Registers the board's active block device (e.g., SdCardSpi or SdCardSdmmc) for FatFs
void RegisterBlockDevice(IBlockDevice* device) noexcept;

} // namespace DiskIo

} // namespace Drone
