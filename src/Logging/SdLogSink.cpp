#include "Logging/SdLogSink.h"

namespace Drone
{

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
        if (f_mount(&fs_, "", 1) != FR_OK)
        {
            mounted_ = false;
            return false;
        }
        mounted_ = true;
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
                return true;
            }
            return false;
        }
        if (stat_res != FR_OK)
        {
            // Card error / unmounted
            mounted_ = false;
            return false;
        }
    }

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
