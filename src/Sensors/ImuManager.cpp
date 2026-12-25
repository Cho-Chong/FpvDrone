#include "Sensors/ImuManager.h"

namespace Drone
{

bool ImuManager::RegisterImu(IImu* imu) noexcept
{
    if (imu == nullptr || count_ >= kMaxImus)
    {
        return false;
    }

    imus_[count_] = imu;
    ++count_;
    return true;
}

bool ImuManager::InitAll() noexcept
{
    bool any_ok = false;
    for (std::size_t i = 0U; i < count_; ++i)
    {
        if (imus_[i]->Init())
        {
            if (!any_ok)
            {
                active_index_ = i;
            }
            any_ok = true;
        }
    }
    return any_ok;
}

void ImuManager::StartAllDmaReads() noexcept
{
    for (std::size_t i = 0U; i < count_; ++i)
    {
        if (imus_[i]->IsHealthy())
        {
            (void)imus_[i]->StartSampleDma();
        }
    }
}

bool ImuManager::GetSample(ImuSample& out) noexcept
{
    out.valid = false;
    if (count_ == 0U)
    {
        return false;
    }

    // Single-IMU fast path (e.g. Matek F405-CTR)
    if (count_ == 1U)
    {
        return imus_[0]->IsHealthy() && imus_[0]->ReadSample(out);
    }

    // Multi-IMU policies (e.g. dual-IMU Matek H743-SLIM)
    switch (policy_)
    {
        case ImuSelectionPolicy::PrimaryOnly:
            return imus_[0]->IsHealthy() && imus_[0]->ReadSample(out);

        case ImuSelectionPolicy::PrimaryWithFailover:
            // TODO: Add health/divergence checks (SPI timeout, saturation, gyro disagreement)
            //       before switching active_index_ to a backup IMU.
            if (imus_[active_index_]->IsHealthy() && imus_[active_index_]->ReadSample(out))
            {
                return true;
            }
            for (std::size_t i = 0U; i < count_; ++i)
            {
                if (i != active_index_ && imus_[i]->IsHealthy() && imus_[i]->ReadSample(out))
                {
                    active_index_ = i;
                    return true;
                }
            }
            return false;

        case ImuSelectionPolicy::AverageBoth:
            // TODO: Read all healthy IMUs, average gyro_rads & accel_mps2 across healthy count,
            //       and fall back cleanly to the remaining healthy IMU if one drops out.
            return imus_[active_index_]->IsHealthy() && imus_[active_index_]->ReadSample(out);
    }

    return false;
}

} // namespace Drone
