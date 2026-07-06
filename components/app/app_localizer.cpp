#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "app_register_map.h"
#include "app_localizer.h"
#include "app_roi.h"

#include "esp_log.h"
#include "esp_err.h"
#include <atomic>
#include <bit>

#include "hx711.h"
#include "load_cell.h"
#include "localizer.h"

namespace LocalizerAppRegs
{
    using enum reg_type_t;

    // Absolute Harp addresses
    constexpr uint8_t LOCALIZER_CONFIG          = AppRegisterMap::LocalizerBaseAddress + LOCALIZER_CONFIG_REL;
    constexpr uint8_t LOCALIZER_POSITION        = AppRegisterMap::LocalizerBaseAddress + LOCALIZER_POSITION_REL;
    constexpr uint8_t LOCALIZER_WEIGHT          = AppRegisterMap::LocalizerBaseAddress + LOCALIZER_WEIGHT_REL;
    constexpr uint8_t LOCALIZER_MIN_WEIGHT      = AppRegisterMap::LocalizerBaseAddress + LOCALIZER_MIN_WEIGHT_REL;
    constexpr uint8_t LOCALIZER_FILTER_ALPHA    = AppRegisterMap::LocalizerBaseAddress + LOCALIZER_FILTER_ALPHA_REL;

    namespace
    {
        constexpr char kTag[] = "app:localizer";

        constexpr float kDefaultPlatformWidth  = 300.0f; // mm
        constexpr float kDefaultPlatformHeight = 300.0f; // mm

        std::atomic<bool> isCalibrating = false;

        constexpr uint8_t kLocalizerChannelCount = 4;
        constexpr localizer::Vec2f kLocalizerPositions[kLocalizerChannelCount] = {
            { 0.0f * kDefaultPlatformWidth,  1.0f * kDefaultPlatformHeight },
            { 1.0f * kDefaultPlatformWidth,  1.0f * kDefaultPlatformHeight },
            { 1.0f * kDefaultPlatformWidth,  0.0f * kDefaultPlatformHeight },
            { 0.0f * kDefaultPlatformWidth,  0.0f * kDefaultPlatformHeight }
        };
        constexpr float kLocalizerMinDetectableWeight = 10.0f; // grams
        constexpr float kLocalizerDefaultFilterAlpha = 1.0f;
        localizer::HX711Group kAdcGroup(GPIO_NUM_5,
                                        (const gpio_num_t[]){ GPIO_NUM_15,
                                                              GPIO_NUM_16,
                                                              GPIO_NUM_17,
                                                              GPIO_NUM_18 },
                                        kLocalizerChannelCount,
                                        localizer::HX711Gain::ChannelA_64);
        localizer::LoadCellGroup kLoadCells(kAdcGroup, kLocalizerChannelCount);

        localizer::Localizer kLocalizer(kLoadCells,
                                        kLocalizerChannelCount,
                                        kLocalizerPositions,
                                        kLocalizerMinDetectableWeight,
                                        localizer::NoWeightPolicy::Ignore);
        localizer::CoP kCoP{};

        void update_cop_task(void *arg)
        {
            TickType_t last_tick = xTaskGetTickCount();

            while (true)
            {
                if (kLocalizer.getCoP(kCoP, pdMS_TO_TICKS(20)))
                {
                    const TickType_t now_tick = xTaskGetTickCount();
                    float dt_ms = static_cast<float>(pdTICKS_TO_MS(now_tick - last_tick));
                    last_tick = now_tick;
                    if (dt_ms <= 0.0f)
                    {
                        dt_ms = 20.0f;
                    }

                    values.R_LOCALIZER_POSITION[0] = kCoP.position.x;
                    values.R_LOCALIZER_POSITION[1] = kCoP.position.y;
                    values.R_LOCALIZER_WEIGHT      = kCoP.total_weight;

                    if ((values.R_LOCALIZER_CONFIG & LOCALIZER_CONFIG_ENABLE_ROI_MASK) && (!isCalibrating))
                    {
                        RoiAppRegs::on_new_position(
                            values.R_LOCALIZER_POSITION[0],
                            values.R_LOCALIZER_POSITION[1],
                            dt_ms);
                    }

                    if ((values.R_LOCALIZER_CONFIG & LOCALIZER_CONFIG_STREAM_POSITION_MASK) && (!isCalibrating))
                    {
                        HarpCore::send_harp_reply(EVENT, LOCALIZER_POSITION);
                    }

                    if (((values.R_LOCALIZER_CONFIG & LOCALIZER_CONFIG_STREAM_WEIGHT_MASK)) && (!isCalibrating))
                    {
                        HarpCore::send_harp_reply(EVENT, LOCALIZER_WEIGHT);
                    }
                }
            }
        }
    }

    RegValues values
    {
        .R_LOCALIZER_CONFIG = 0x00 |
                              LOCALIZER_CONFIG_STREAM_POSITION_MASK |
                              LOCALIZER_CONFIG_NO_WEIGHT_POLICY_IGNORE_MASK,
        .R_LOCALIZER_POSITION = { 0.0f, 0.0f },
        .R_LOCALIZER_WEIGHT = 0.0f,
        .R_LOCALIZER_MIN_WEIGHT = kLocalizerMinDetectableWeight,
        .R_LOCALIZER_FILTER_ALPHA = kLocalizerDefaultFilterAlpha
    };

    void update()
    {
    }

    void reset()
    {
        kLoadCells.enableFilter(true);
        kLocalizer.setFilterAlpha(kLocalizerDefaultFilterAlpha);
        kLocalizer.setMinTotalWeight(kLocalizerMinDetectableWeight);
        kLocalizer.init();
        
        // FIXME: Temporary solution until we implement a proper
        //        calibration routine and related register interface.
        isCalibrating = true;
        kLocalizer.start();
        ESP_LOGI(kTag, "Taring...");
        vTaskDelay(pdMS_TO_TICKS(3000));
        kLocalizer.tare(50, pdMS_TO_TICKS(1000));
        ESP_LOGI(kTag, "Calibrating...");
        vTaskDelay(pdMS_TO_TICKS(3000));
        kLocalizer.calibrate(41.5, 50, pdMS_TO_TICKS(1000));
        ESP_LOGI(kTag, "Initialization complete.");
        kLocalizer.stop();
        isCalibrating = false;
        // ------------------------------------------------------------

        if (values.R_LOCALIZER_CONFIG & LOCALIZER_CONFIG_ENABLE_MASK)
        {
            kLocalizer.start();
        }

        TaskHandle_t updateCoPTaskHandle = nullptr;
        xTaskCreatePinnedToCore(
            update_cop_task,
            "update_cop_task",
            4096,
            nullptr,
            5,
            &updateCoPTaskHandle,
            1
        );
    }

    void write_localizer_config(msg_t &msg)
    {
        if (msg.header.payload_type != reg_type_t::U8 || msg.header.payload_length() != 1)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        uint8_t config = *((uint8_t *)msg.payload);
        values.R_LOCALIZER_CONFIG = config;

        // Update localizer settings based on the new configuration
        bool enable = config & LOCALIZER_CONFIG_ENABLE_MASK;
        bool streamPosition = config & LOCALIZER_CONFIG_STREAM_POSITION_MASK;
        bool streamWeight = config & LOCALIZER_CONFIG_STREAM_WEIGHT_MASK;
        bool enableROI = config & LOCALIZER_CONFIG_ENABLE_ROI_MASK;
        localizer::NoWeightPolicy noWeightPolicy = static_cast<localizer::NoWeightPolicy>(
                (config & LOCALIZER_CONFIG_NO_WEIGHT_POLICY_MASK) >> std::countr_zero(LOCALIZER_CONFIG_NO_WEIGHT_POLICY_MASK)
            );
        
        kLocalizer.setNoWeightPolicy(noWeightPolicy);

        // TODO: update the localizer's ROI settings

        if (enable && !kLocalizer.isRunning())
        { kLocalizer.start(); }
        else if (!enable && kLocalizer.isRunning())
        { kLocalizer.stop(); }

        ESP_LOGI(kTag, "Localizer config updated: enable=%d, stream_position=%d, stream_weight=%d, enable_roi=%d, no_weight_policy=%d",
                 enable,
                 streamPosition,
                 streamWeight,
                 enableROI,
                 noWeightPolicy);

        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    void write_min_weight(msg_t &msg)
    {
        if (msg.header.payload_type != reg_type_t::Float || msg.header.payload_length() != 1)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        values.R_LOCALIZER_MIN_WEIGHT = *((float *)msg.payload);
        kLocalizer.setMinTotalWeight(values.R_LOCALIZER_MIN_WEIGHT);

        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    void write_filter_alpha(msg_t &msg)
    {
        if (msg.header.payload_type != reg_type_t::Float || msg.header.payload_length() != 1)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }
 
        values.R_LOCALIZER_FILTER_ALPHA = *((float *)msg.payload);;

        if (kLocalizer.setFilterAlpha(values.R_LOCALIZER_FILTER_ALPHA) != ESP_OK)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }
}