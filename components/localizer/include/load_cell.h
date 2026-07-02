#pragma once

#include <stdint.h>
#include <stddef.h>

#include "igeneric_adc.h"
#include "hx711.h"

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

namespace localizer
{
    // ------------------------------------------------------------
    // Single sample
    // ------------------------------------------------------------

    struct LoadCellSample : public localizer::AdcRawSample
    {
        float value    = 0.0f;  // Weight (after scale/offset applied and filtering if enabled)
        bool  filtered = false; // Whether the value was filtered (if filtering is enabled)
    };

    // ------------------------------------------------------------
    // Group sample
    // ------------------------------------------------------------

    struct LoadCellGroupSample : public localizer::AdcRawGroupSample
    {
        float values[kMaxAdcGroupChannels] = {};    // Weights (after scale/offset applied and filtering if enabled)
        bool filtered                      = false; // Whether the values were filtered (if filtering is enabled)
    };

    // ------------------------------------------------------------
    // Base (stateless utilities)
    // ------------------------------------------------------------

    namespace detail
    {
        class LoadCellBase
        {
        public:
            static float convert(float raw,
                                float offset,
                                float scale);

            static float filter(float x,
                                float *buffer,
                                size_t &buffer_count);

            static void resetFilter(size_t& buffer_count);

            constexpr static size_t kFilterLength = 5;
        };
    }


    // ============================================================
    // Single channel
    // ============================================================

    class LoadCell
    {
    public:
        LoadCell(IGenericADC& adc,
                 float scale  = 1.0f,
                 float offset = 0.0f);

        esp_err_t init();
        esp_err_t start();
        esp_err_t stop();

        bool isRunning() const;

        bool getSample(LoadCellSample& out,
                       TickType_t timeout);

        // Calibration
        esp_err_t tare(uint16_t samples,
                       TickType_t timeout);

        esp_err_t calibrate(float known_weight,
                            uint16_t samples,
                            TickType_t timeout);

        esp_err_t setScale(float scale);
        void setOffset(float offset);

        // Filtering
        esp_err_t enableFilter(bool enable);
        bool isFilterEnabled() const;

        void resetFilter();

    private:
        IGenericADC& adc_;

        float   scale_;
        float   offset_;

        bool    filter_enabled_                                                             = false;
        float   filter_buffer_[detail::LoadCellBase::kFilterLength] = {};
        size_t  filter_buffer_count_                                = 0;
    };

    // ============================================================
    // Multi channel
    // ============================================================

    class LoadCellGroup
    {
    public:
        LoadCellGroup(IGenericADCGroup& adc,
                      size_t channel_count);

        esp_err_t init();
        esp_err_t start();
        esp_err_t stop();

        bool isRunning() const;

        bool getSample(LoadCellGroupSample& out,
                       TickType_t timeout);

        // Calibration
        esp_err_t tare(size_t channel,
                       uint16_t samples,
                       TickType_t timeout);
        esp_err_t tare(uint16_t samples,
                       TickType_t timeout);

        esp_err_t calibrate(size_t channel,
                            float known_weight,
                            uint16_t samples,
                            TickType_t timeout);
        esp_err_t calibrate(float known_weight,
                            uint16_t samples,
                            TickType_t timeout);

        esp_err_t setScale(size_t channel, float scale);
        esp_err_t setOffset(size_t channel, float offset);

        // Filtering
        esp_err_t enableFilter(bool enable);
        bool isFilterEnabled() const;

        void resetFilter(size_t channel);
        void resetFilter();

    private:
        IGenericADCGroup&   adc_;
        size_t              channel_count_;

        float   scale_[kMaxAdcGroupChannels];
        float   offset_[kMaxAdcGroupChannels];
        
        bool    filter_enabled_                                                             = false;
        float   filter_buffer_[kMaxAdcGroupChannels][detail::LoadCellBase::kFilterLength]   = {};
        size_t  filter_buffer_count_[kMaxAdcGroupChannels]                                  = {};
    };
}