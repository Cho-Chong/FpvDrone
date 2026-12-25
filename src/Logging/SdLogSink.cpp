#include "Logging/SdLogSink.h"

#include "FreeRTOS.h"
#include "task.h"

#include "Logging/Logger.h"

namespace Drone
{

namespace
{
std::uint32_t GetLogTimestampUs() noexcept
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        return static_cast<std::uint32_t>(xTaskGetTickCount()) * 1000U;
    }
    return 0U;
}

char HexNibble(std::uint8_t v) noexcept
{
    v &= 0x0FU;
    return static_cast<char>(v < 10U ? ('0' + v) : ('A' + (v - 10U)));
}

void LogFResult(drone_LogSeverity sev, const char* prefix, FRESULT res) noexcept
{
    char buf[96];
    std::size_t n = 0U;
    while (prefix[n] != '\0' && n < (sizeof(buf) - 6U))
    {
        buf[n] = prefix[n];
        ++n;
    }
    const auto code = static_cast<std::uint8_t>(res);
    buf[n++] = '0';
    buf[n++] = 'x';
    buf[n++] = HexNibble(static_cast<std::uint8_t>(code >> 4U));
    buf[n++] = HexNibble(code);
    buf[n]   = '\0';

    Logger::Instance().LogText(sev, GetLogTimestampUs(), {buf, n});
}

void LogOpenedFile(const char* filename) noexcept
{
    constexpr const char kPrefix[] = "sd_sink: opened ";
    char buf[48];
    std::size_t n = 0U;
    while (kPrefix[n] != '\0' && n < sizeof(buf) - 1U)
    {
        buf[n] = kPrefix[n];
        ++n;
    }
    std::size_t j = 0U;
    while (filename[j] != '\0' && n < sizeof(buf) - 1U)
    {
        buf[n++] = filename[j++];
    }
    buf[n] = '\0';

    Logger::Instance().Info(GetLogTimestampUs(), {buf, n});
}
} // namespace

SdLogSink::~SdLogSink()
{
    Close();
}

void SdLogSink::FormatLogFilename(std::uint16_t index, char (&out)[13]) noexcept
{
    out[0]  = 'L';
    out[1]  = 'O';
    out[2]  = 'G';
    out[3]  = static_cast<char>('0' + (index / 100U) % 10U);
    out[4]  = static_cast<char>('0' + (index / 10U) % 10U);
    out[5]  = static_cast<char>('0' + (index % 10U));
    out[6]  = '.';
    out[7]  = 'B';
    out[8]  = 'I';
    out[9]  = 'N';
    out[10] = '\0';
}

bool SdLogSink::Init()
{
    if (file_open_)
    {
        Close();
    }

    if (!mounted_)
    {
        // Mount immediately (opt = 1) so missing/unready cards fail fast
        const FRESULT mount_res = f_mount(&fs_, "", 1);
        if (mount_res != FR_OK)
        {
            LogFResult(drone_LogSeverity_LOG_SEVERITY_ERROR, "sd_sink: f_mount failed, FR=", mount_res);
            mounted_ = false;
            return false;
        }
        mounted_ = true;
        Logger::Instance().Info(GetLogTimestampUs(), "sd_sink: FAT32 mounted ok");
    }

    return OpenNextFile();
}

bool SdLogSink::OpenNextFile()
{
    if (!mounted_)
    {
        return false;
    }

    if (file_open_)
    {
        Close();
    }

    FILINFO info{};
    for (std::uint16_t idx = 0U; idx < 1000U; ++idx)
    {
        FormatLogFilename(idx, filename_);
        const FRESULT stat_res = f_stat(filename_, &info);
        if (stat_res == FR_NO_FILE)
        {
            const FRESULT open_res = f_open(&file_, filename_, FA_CREATE_ALWAYS | FA_WRITE);
            if (open_res == FR_OK)
            {
                file_open_ = true;
                LogOpenedFile(filename_);
                return true;
            }
            LogFResult(drone_LogSeverity_LOG_SEVERITY_ERROR, "sd_sink: f_open failed, FR=", open_res);
            return false;
        }
        if (stat_res != FR_OK)
        {
            // Card error / unmounted
            LogFResult(drone_LogSeverity_LOG_SEVERITY_ERROR, "sd_sink: f_stat failed, FR=", stat_res);
            mounted_ = false;
            return false;
        }
    }

    Logger::Instance().Error(GetLogTimestampUs(), "sd_sink: log slots LOG000-LOG999 full");
    return false;
}

bool SdLogSink::Write(std::span<const std::uint8_t> data)
{
    if (!IsReady() || data.empty())
    {
        return IsReady();
    }

    UINT bytes_written = 0U;
    const FRESULT res = f_write(&file_, data.data(), static_cast<UINT>(data.size()), &bytes_written);
    if (res != FR_OK || bytes_written != data.size())
    {
        return false;
    }

    return true;
}

bool SdLogSink::Flush()
{
    if (!IsReady())
    {
        return false;
    }
    return f_sync(&file_) == FR_OK;
}

void SdLogSink::Close()
{
    if (file_open_)
    {
        (void)f_sync(&file_);
        (void)f_close(&file_);
        file_open_ = false;
    }
}

} // namespace Drone
