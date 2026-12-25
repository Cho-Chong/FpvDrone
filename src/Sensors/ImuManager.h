#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "Interfaces/IImu.h"

namespace Drone
{

enum class ImuSelectionPolicy : std::uint8_t
{
    PrimaryOnly = 0U,
    PrimaryWithFailover,
    AverageBoth,
};

/**
 * Frontend / Backend IMU manager supporting 1..kMaxImus heterogeneous IImu* drivers.
 *
 * - Matek F405-CTR registers 1 IMU (MPU-6000 on SPI1).
 * - Dual-IMU boards (e.g. Matek H743-SLIM) register 2 IMUs (ICM-42688-P + BMI270).
 * - Control loops always consume a single normalized FRD ImuSample via GetSample().
 */
class ImuManager
{
public:
    static constexpr std::size_t kMaxImus = 2U;

    ImuManager() noexcept = default;

    // Register up to kMaxImus concrete backends (called by Board BSP at startup)
    bool RegisterImu(IImu* imu) noexcept;

    // Initializes all registered IMUs; returns true if at least one IMU came up healthy
    bool InitAll() noexcept;

    // Kicks off async SPI DMA reads on all registered IMUs in parallel (called from 8 kHz loop)
    void StartAllDmaReads() noexcept;

    // Produces one fused/selected FRD ImuSample according to the active policy
    bool GetSample(ImuSample& out) noexcept;

    void SetPolicy(ImuSelectionPolicy policy) noexcept { policy_ = policy; }
    ImuSelectionPolicy GetPolicy() const noexcept { return policy_; }

    std::size_t Count() const noexcept { return count_; }
    std::size_t ActiveIndex() const noexcept { return active_index_; }

private:
    std::array<IImu*, kMaxImus> imus_{};
    std::size_t        count_        = 0U;
    std::size_t        active_index_ = 0U;
    ImuSelectionPolicy policy_       = ImuSelectionPolicy::PrimaryWithFailover;
};

} // namespace Drone
