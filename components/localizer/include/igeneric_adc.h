#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

namespace localizer
{

    /**
     * @brief Raw ADC sample (backend layer, no processing applied)
     */
    struct AdcRawSample
    {
        int64_t  t_us      = 0;     // Timestamp (esp_timer_get_time)
        int32_t  raw       = 0;     // Raw ADC value (backend-specific format)
        uint32_t sequence  = 0;     // Monotonic sequence counter
        bool     valid     = false; // Whether the sample is valid
    };

    /**
     * @brief Generic asynchronous ADC interface.
     *
     * This interface represents a backend capable of acquiring raw samples
     * asynchronously (e.g., via task + ISR, DMA, or polling loop).
     *
     * It intentionally does NOT include:
     *  - calibration (scale, offset)
     *  - filtering
     *  - unit conversion
     *
     * Those belong to higher layers (e.g., LoadCell).
     */
    class IGenericADC
    {
    public:
        virtual ~IGenericADC() = default;

        // ---------------------------------------------------------------------
        // Lifecycle
        // ---------------------------------------------------------------------

        /**
         * @brief Initialize hardware and resources.
         */
        virtual esp_err_t init() = 0;

        /**
         * @brief Start asynchronous acquisition.
         */
        virtual esp_err_t start() = 0;

        /**
         * @brief Stop acquisition and release runtime resources.
         */
        virtual esp_err_t stop() = 0;

        /**
         * @brief Whether acquisition is currently running.
         */
        virtual bool isRunning() const = 0;

        // ---------------------------------------------------------------------
        // Sample retrieval
        // ---------------------------------------------------------------------

        /**
         * @brief Get next available sample from the queue.
         *
         * @param[out] out            Output sample
         * @param[in]  timeout_ticks  FreeRTOS timeout
         * @return true if a sample was received
         */
        virtual bool getSample(AdcRawSample &out, TickType_t timeout_ticks) = 0;

        /**
         * @brief Get the most recent sample (non-blocking).
         *
         * @param[out] out Output sample
         * @return true if a valid sample exists
         */
        virtual bool getLatestSample(AdcRawSample &out) const = 0;
    };

    /**
     * @brief Maximum number of channels supported by a generic ADC group.
     */
    static constexpr size_t kMaxAdcGroupChannels = 8;

    /**
     * @brief Raw ADC group sample (backend layer, no processing applied)
     */
    struct AdcRawGroupSample
    {
        int64_t  t_us                       = 0;     // Timestamp (esp_timer_get_time)
        int32_t  raw[kMaxAdcGroupChannels]  = {};    // Raw ADC value (backend-specific format)
        uint32_t sequence                   = 0;     // Monotonic sequence counter
        bool     valid                      = false; // Whether the sample is valid
        uint32_t valid_mask                 = 0;     // Bitmask indicating which channels have valid samples
        size_t   channel_count              = 0;     // Number of channels in the sample
    };

    /**
     * @brief Generic asynchronous ADC group interface.
     * 
     * This interface represents a backend capable of acquiring raw samples
     * from multiple channels asynchronously (e.g., via task + ISR, DMA, or polling loop).
     * 
     * It intentionally does NOT include:
     *  - calibration (scale, offset)
     *  - filtering
     *  - unit conversion
     * 
     * Those belong to higher layers (e.g., LoadCell).
     */
    class IGenericADCGroup
    {
    public:
        virtual ~IGenericADCGroup() = default;

        virtual esp_err_t init() = 0;
        virtual esp_err_t start() = 0;
        virtual esp_err_t stop() = 0;

        virtual bool isRunning() const = 0;

        virtual size_t channelCount() const = 0;

        virtual bool getSample(AdcRawGroupSample& out,
                               TickType_t timeout_ticks) = 0;

        virtual bool getLatestSample(AdcRawGroupSample& out) const = 0;
    };
}