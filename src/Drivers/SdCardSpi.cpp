#include "Drivers/SdCardSpi.h"

#include "stm32f4xx.h"

#include "Hal/Spi3Dma.h"

#include "FreeRTOS.h"
#include "task.h"

namespace Drone
{

namespace
{
// SD SPI Commands
constexpr std::uint8_t kCmd0   = 0U;         // GO_IDLE_STATE
constexpr std::uint8_t kCmd8   = 8U;         // SEND_IF_COND
constexpr std::uint8_t kCmd12  = 12U;        // STOP_TRANSMISSION
constexpr std::uint8_t kCmd16  = 16U;        // SET_BLOCKLEN
constexpr std::uint8_t kCmd17  = 17U;        // READ_SINGLE_BLOCK
constexpr std::uint8_t kCmd18  = 18U;        // READ_MULTIPLE_BLOCK
constexpr std::uint8_t kCmd24  = 24U;        // WRITE_BLOCK
constexpr std::uint8_t kCmd25  = 25U;        // WRITE_MULTIPLE_BLOCK
constexpr std::uint8_t kCmd55  = 55U;        // APP_CMD
constexpr std::uint8_t kCmd58  = 58U;        // READ_OCR
constexpr std::uint8_t kAcmd41 = 0x80U | 41U; // SD_SEND_OP_COND

constexpr std::uint8_t kTokenSingle    = 0xFEU;
constexpr std::uint8_t kTokenMultiWr   = 0xFCU;
constexpr std::uint8_t kTokenStopTran  = 0xFDU;

constexpr std::size_t  kSectorSize     = 512U;

void YieldMs(std::uint32_t ms) noexcept
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
    else
    {
        for (std::uint32_t i = 0U; i < ms * 2000U; ++i)
        {
            __NOP();
        }
    }
}
} // namespace

SdCardSpi& SdCardSpi::Instance() noexcept
{
    static SdCardSpi instance;
    return instance;
}

void SdCardSpi::Deselect() noexcept
{
    auto& spi = Spi3Dma::Instance();
    spi.CsHigh();
    (void)spi.TransferByte(0xFFU); // Extra 8 clocks so SD releases MISO
}

bool SdCardSpi::WaitReady(std::uint32_t timeout_ms) noexcept
{
    auto& spi = Spi3Dma::Instance();

    // Quick initial poll before yielding (most busy intervals finish in <1 ms)
    for (std::uint32_t i = 0U; i < 64U; ++i)
    {
        if (spi.TransferByte(0xFFU) == 0xFFU)
        {
            return true;
        }
    }

    for (std::uint32_t elapsed = 0U; elapsed < timeout_ms; ++elapsed)
    {
        YieldMs(1U);
        if (spi.TransferByte(0xFFU) == 0xFFU)
        {
            return true;
        }
    }
    return false;
}

bool SdCardSpi::Select() noexcept
{
    auto& spi = Spi3Dma::Instance();
    spi.CsLow();
    (void)spi.TransferByte(0xFFU);
    if (WaitReady(500U))
    {
        return true;
    }
    Deselect();
    return false;
}

std::uint8_t SdCardSpi::SendCmd(std::uint8_t cmd, std::uint32_t arg) noexcept
{
    auto& spi = Spi3Dma::Instance();

    // ACMD<n> is CMD55 followed by CMD<n>
    if ((cmd & 0x80U) != 0U)
    {
        cmd &= 0x7FU;
        const std::uint8_t r = SendCmd(kCmd55, 0U);
        if (r > 1U)
        {
            return r;
        }
    }

    if (cmd != kCmd12)
    {
        Deselect();
        if (!Select())
        {
            return 0xFFU;
        }
    }

    // 6-byte command packet
    (void)spi.TransferByte(static_cast<std::uint8_t>(0x40U | cmd));
    (void)spi.TransferByte(static_cast<std::uint8_t>((arg >> 24U) & 0xFFU));
    (void)spi.TransferByte(static_cast<std::uint8_t>((arg >> 16U) & 0xFFU));
    (void)spi.TransferByte(static_cast<std::uint8_t>((arg >> 8U)  & 0xFFU));
    (void)spi.TransferByte(static_cast<std::uint8_t>(arg & 0xFFU));

    std::uint8_t crc = 0x01U; // Dummy CRC + stop bit
    if (cmd == kCmd0)
    {
        crc = 0x95U;
    }
    else if (cmd == kCmd8)
    {
        crc = 0x87U;
    }
    (void)spi.TransferByte(crc);

    if (cmd == kCmd12)
    {
        (void)spi.TransferByte(0xFFU); // Discard stuff byte on STOP_TRANSMISSION
    }

    // Wait up to 10 bytes for R1 response (MSB == 0)
    std::uint8_t resp = 0xFFU;
    for (std::uint8_t n = 0U; n < 10U; ++n)
    {
        resp = spi.TransferByte(0xFFU);
        if ((resp & 0x80U) == 0U)
        {
            break;
        }
    }
    return resp;
}

bool SdCardSpi::Init() noexcept
{
    auto& spi = Spi3Dma::Instance();
    spi.Init();
    spi.SetSlowClock();

    initialized_ = false;
    high_capacity_ = false;

    // 1. Power-up sequence: CS HIGH + >= 74 dummy clock cycles (10 bytes = 80 clocks)
    spi.CsHigh();
    for (int i = 0; i < 10; ++i)
    {
        (void)spi.TransferByte(0xFFU);
    }

    // 2. CMD0: Enter SPI Idle state (R1 == 0x01)
    if (SendCmd(kCmd0, 0U) != 0x01U)
    {
        Deselect();
        return false;
    }

    // 3. CMD8: Check SD v2.0+ voltage range (2.7–3.6V, check pattern 0xAA)
    if (SendCmd(kCmd8, 0x000001AAU) == 0x01U)
    {
        std::uint8_t ocr[4];
        for (int i = 0; i < 4; ++i)
        {
            ocr[i] = spi.TransferByte(0xFFU);
        }

        if (ocr[2] == 0x01U && ocr[3] == 0xAAU)
        {
            // Wait for card to leave idle via ACMD41 with HCS bit (0x40000000)
            bool ready = false;
            for (std::uint32_t ms = 0U; ms < 1000U; ++ms)
            {
                if (SendCmd(kAcmd41, 0x40000000U) == 0x00U)
                {
                    ready = true;
                    break;
                }
                YieldMs(1U);
            }

            if (ready && SendCmd(kCmd58, 0U) == 0x00U)
            {
                for (int i = 0; i < 4; ++i)
                {
                    ocr[i] = spi.TransferByte(0xFFU);
                }
                high_capacity_ = ((ocr[0] & 0x40U) != 0U); // CCS bit
                initialized_ = true;
            }
        }
    }
    else
    {
        // SD v1.x fallback
        bool ready = false;
        for (std::uint32_t ms = 0U; ms < 1000U; ++ms)
        {
            if (SendCmd(kAcmd41, 0U) == 0x00U)
            {
                ready = true;
                break;
            }
            YieldMs(1U);
        }
        if (ready && SendCmd(kCmd16, kSectorSize) == 0x00U)
        {
            high_capacity_ = false;
            initialized_ = true;
        }
    }

    Deselect();

    if (initialized_)
    {
        spi.SetFastClock();
    }
    return initialized_;
}

bool SdCardSpi::ReceiveDataBlock(std::uint8_t* dst, std::size_t len) noexcept
{
    auto& spi = Spi3Dma::Instance();

    // Wait for 0xFE data start token (up to ~200 ms)
    std::uint8_t token = 0xFFU;
    for (std::uint32_t i = 0U; i < 20000U; ++i)
    {
        token = spi.TransferByte(0xFFU);
        if (token != 0xFFU)
        {
            break;
        }
        if ((i & 0xFFU) == 0xFFU)
        {
            YieldMs(1U);
        }
    }

    if (token != kTokenSingle)
    {
        return false;
    }

    if (!spi.ReadBlockDma(dst, len))
    {
        return false;
    }

    // Discard 2-byte CRC
    (void)spi.TransferByte(0xFFU);
    (void)spi.TransferByte(0xFFU);
    return true;
}

bool SdCardSpi::TransmitDataBlock(const std::uint8_t* src, std::uint8_t token) noexcept
{
    auto& spi = Spi3Dma::Instance();

    if (!WaitReady(500U))
    {
        return false;
    }

    (void)spi.TransferByte(token);
    if (token == kTokenStopTran)
    {
        return true;
    }

    if (!spi.WriteBlockDma(src, kSectorSize))
    {
        return false;
    }

    // Dummy 2-byte CRC
    (void)spi.TransferByte(0xFFU);
    (void)spi.TransferByte(0xFFU);

    // Data response token: xxx00101 (0x05) = data accepted
    const std::uint8_t resp = spi.TransferByte(0xFFU);
    return (resp & 0x1FU) == 0x05U;
}

bool SdCardSpi::ReadSectors(std::uint8_t* dst, std::uint32_t sector, std::uint32_t count) noexcept
{
    if (!initialized_ || count == 0U || dst == nullptr)
    {
        return false;
    }

    const std::uint32_t addr = high_capacity_ ? sector : (sector * kSectorSize);
    bool ok = false;

    if (count == 1U)
    {
        if (SendCmd(kCmd17, addr) == 0x00U)
        {
            ok = ReceiveDataBlock(dst, kSectorSize);
        }
    }
    else
    {
        if (SendCmd(kCmd18, addr) == 0x00U)
        {
            ok = true;
            for (std::uint32_t i = 0U; i < count; ++i)
            {
                if (!ReceiveDataBlock(dst + (i * kSectorSize), kSectorSize))
                {
                    ok = false;
                    break;
                }
            }
            (void)SendCmd(kCmd12, 0U);
        }
    }

    Deselect();
    return ok;
}

bool SdCardSpi::WriteSectors(const std::uint8_t* src, std::uint32_t sector, std::uint32_t count) noexcept
{
    if (!initialized_ || count == 0U || src == nullptr)
    {
        return false;
    }

    const std::uint32_t addr = high_capacity_ ? sector : (sector * kSectorSize);
    bool ok = false;

    if (count == 1U)
    {
        if (SendCmd(kCmd24, addr) == 0x00U)
        {
            ok = TransmitDataBlock(src, kTokenSingle);
        }
    }
    else
    {
        if (SendCmd(kCmd25, addr) == 0x00U)
        {
            ok = true;
            for (std::uint32_t i = 0U; i < count; ++i)
            {
                if (!TransmitDataBlock(src + (i * kSectorSize), kTokenMultiWr))
                {
                    ok = false;
                    break;
                }
            }
            if (!TransmitDataBlock(nullptr, kTokenStopTran))
            {
                ok = false;
            }
        }
    }

    Deselect();
    return ok;
}

bool SdCardSpi::Sync() noexcept
{
    if (!initialized_)
    {
        return false;
    }
    if (!Select())
    {
        return false;
    }
    Deselect();
    return true;
}

} // namespace Drone
