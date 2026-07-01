#include "hx711.h"

#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

namespace localizer
{
    namespace
    {
        constexpr char kHx711Tag[]      = "hx711";
        constexpr char kHx711GroupTag[] = "hx711_group";
    }

    namespace detail
    {
        // ===============================================================
        //                        HX711Base
        // ===============================================================

        HX711Base::HX711Base(const char* tag, size_t queue_item_size)
            : tag_(tag)
            , queue_item_size_(queue_item_size)
        {
        }

        HX711Base::~HX711Base()
        {
            releaseResources();
        }

        esp_err_t HX711Base::init()
        {
            if (initialized_)
            {
                return ESP_ERR_INVALID_STATE;
            }

            ESP_RETURN_ON_ERROR(validatePins(), tag_, "invalid pins");
            ESP_RETURN_ON_ERROR(configurePins(), tag_, "config failed");

            sample_queue_ = xQueueCreate(kQueueLength, queue_item_size_);
            if (sample_queue_ == nullptr)
            {
                return ESP_ERR_NO_MEM;
            }

            started_sem_ = xSemaphoreCreateBinary();
            if (started_sem_ == nullptr)
            {
                releaseResources();
                return ESP_ERR_NO_MEM;
            }

            stopped_sem_ = xSemaphoreCreateBinary();
            if (stopped_sem_ == nullptr)
            {
                releaseResources();
                return ESP_ERR_NO_MEM;
            }

            const esp_err_t err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
            if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
            {
                releaseResources();
                return err;
            }

            initialized_ = true;
            return ESP_OK;
        }

        esp_err_t HX711Base::start()
        {
            if (!initialized_)
            {
                return ESP_ERR_INVALID_STATE;
            }

            portENTER_CRITICAL(&state_mux_);

            if (running_)
            {
                portEXIT_CRITICAL(&state_mux_);
                return ESP_OK;
            }

            stop_requested_ = false;
            portEXIT_CRITICAL(&state_mux_);

            resetSampleState();
            clearSyncSemaphores();

            TaskHandle_t new_task = nullptr;

            const BaseType_t ok = xTaskCreatePinnedToCore(
                &HX711Base::acquisitionTaskEntry,
                tag_,
                kTaskStackWords,
                this,
                kTaskPriority,
                &new_task,
                kTaskCore);

            if (ok != pdPASS || new_task == nullptr)
            {
                return ESP_ERR_NO_MEM;
            }

            portENTER_CRITICAL(&state_mux_);
            task_handle_ = new_task;
            portEXIT_CRITICAL(&state_mux_);

            if (xSemaphoreTake(started_sem_, kStartSyncTimeout) != pdTRUE)
            {
                stop();
                return ESP_ERR_TIMEOUT;
            }

            const esp_err_t err = attachDataReadyInterrupts();
            if (err != ESP_OK)
            {
                stop();
                return err;
            }

            return ESP_OK;
        }

        esp_err_t HX711Base::stop()
        {
            TaskHandle_t task_to_join = nullptr;

            portENTER_CRITICAL(&state_mux_);

            if (!running_ && task_handle_ == nullptr)
            {
                portEXIT_CRITICAL(&state_mux_);
                return ESP_OK;
            }

            stop_requested_ = true;
            portEXIT_CRITICAL(&state_mux_);

            // detach ISR but DO NOT early-return
            esp_err_t err = detachDataReadyInterrupts();

            portENTER_CRITICAL(&state_mux_);
            task_to_join = task_handle_;
            task_handle_ = nullptr;
            portEXIT_CRITICAL(&state_mux_);

            if (task_to_join != nullptr)
            {
                xTaskNotifyGive(task_to_join);

                if (xSemaphoreTake(stopped_sem_, kStopJoinTimeout) != pdTRUE)
                {
                    vTaskDelete(task_to_join);

                    portENTER_CRITICAL(&state_mux_);
                    running_ = false;
                    portEXIT_CRITICAL(&state_mux_);
                }
            }

            portENTER_CRITICAL(&state_mux_);
            stop_requested_ = false;
            portEXIT_CRITICAL(&state_mux_);

            return err;
        }

        bool HX711Base::isRunning() const
        {
            portENTER_CRITICAL(&state_mux_);
            const bool running = running_;
            portEXIT_CRITICAL(&state_mux_);

            return running;
        }

        bool HX711Base::receiveSample(void* out, TickType_t timeout_ticks)
        {
            if (sample_queue_ == nullptr)
            {
                ESP_LOGE(tag_, "not initialized. Run init() first");
                return false;
            }

            return (xQueueReceive(sample_queue_, out, timeout_ticks) == pdTRUE);
        }

        QueueHandle_t HX711Base::sampleQueue() const
        {
            return sample_queue_;
        }

        bool HX711Base::waitUntilReady(TickType_t timeout_ticks) const
        {
            const TickType_t start = xTaskGetTickCount();

            while (!isReadyForRead())
            {
                if (timeout_ticks != portMAX_DELAY)
                {
                    const TickType_t elapsed =
                        xTaskGetTickCount() - start;

                    if (elapsed >= timeout_ticks)
                    {
                        return false;
                    }
                }

                vTaskDelay(pdMS_TO_TICKS(1));
            }

            return true;
        }

        void IRAM_ATTR HX711Base::dataReadyIsr(void* arg)
        {
            auto* self = static_cast<HX711Base*>(arg);
            if (!self) return;

            TaskHandle_t task = nullptr;

            portENTER_CRITICAL_ISR(&self->state_mux_);
            task = self->task_handle_;
            portEXIT_CRITICAL_ISR(&self->state_mux_);

            if (task == nullptr)
            {
                return;
            }

            BaseType_t hp = pdFALSE;
            vTaskNotifyGiveFromISR(task, &hp);
            portYIELD_FROM_ISR(hp);
        }

        void HX711Base::acquisitionTaskEntry(void* arg)
        {
            auto* self = static_cast<HX711Base*>(arg);
            if (self)
            {
                self->runAcquisitionLoop();
            }

            vTaskDelete(nullptr);
        }

        void HX711Base::runAcquisitionLoop()
        {
            portENTER_CRITICAL(&state_mux_);
            running_ = true;
            portEXIT_CRITICAL(&state_mux_);

            xSemaphoreGive(started_sem_);

            while (true)
            {
                portENTER_CRITICAL(&state_mux_);
                bool stop = stop_requested_;
                portEXIT_CRITICAL(&state_mux_);

                if (stop) break;

                bool waited = false;

                while (true)
                {
                    portENTER_CRITICAL(&state_mux_);
                    bool stop_inner = stop_requested_;
                    portEXIT_CRITICAL(&state_mux_);

                    if (stop_inner || isReadyForRead())
                        break;

                    waited = true;
                    ulTaskNotifyTake(pdTRUE, kNotifyTimeoutTicks);
                }

                portENTER_CRITICAL(&state_mux_);
                bool stop_after = stop_requested_;
                portEXIT_CRITICAL(&state_mux_);

                if (stop_after) break;

                acquireAndPublishSample();

                if (!waited)
                {
                    vTaskDelay(1);
                }
            }

            portENTER_CRITICAL(&state_mux_);
            running_ = false;
            portEXIT_CRITICAL(&state_mux_);

            xSemaphoreGive(stopped_sem_);
        }

        int32_t HX711Base::signExtend(uint32_t v, uint8_t bits)
        {
            return static_cast<int32_t>(v << (32 - bits)) >> (32 - bits);
        }

        void HX711Base::clearSyncSemaphores()
        {
            while (xSemaphoreTake(started_sem_, 0) == pdTRUE) {}
            while (xSemaphoreTake(stopped_sem_, 0) == pdTRUE) {}
        }

        void HX711Base::releaseResources()
        {
            if (sample_queue_)
            {
                vQueueDelete(sample_queue_);
                sample_queue_ = nullptr;
            }

            if (started_sem_)
            {
                vSemaphoreDelete(started_sem_);
                started_sem_ = nullptr;
            }

            if (stopped_sem_)
            {
                vSemaphoreDelete(stopped_sem_);
                stopped_sem_ = nullptr;
            }
        }
    }



    // ---------------------------------------------------------------------
    //                                HX711
    // ---------------------------------------------------------------------

    HX711::HX711(gpio_num_t sck_gpio,
                 gpio_num_t dout_gpio,
                 HX711Gain gain)
        : detail::HX711Base(kHx711Tag, sizeof(AdcRawSample))
        , sck_(sck_gpio)
        , dout_(dout_gpio)
        , gain_(gain)
    {
    }

    HX711::~HX711()
    {
        stop();
    }

    esp_err_t HX711::init()
    {
        return detail::HX711Base::init();
    }

    esp_err_t HX711::start()
    {
        return detail::HX711Base::start();
    }

    esp_err_t HX711::stop()
    {
        return detail::HX711Base::stop();
    }

    bool HX711::isRunning() const
    {
        return detail::HX711Base::isRunning();
    }

    bool HX711::getSample(AdcRawSample& out, TickType_t timeout_ticks)
    {
        return receiveSample(&out, timeout_ticks);
    }

    bool HX711::getLatestSample(AdcRawSample& out) const
    {
        portENTER_CRITICAL(&sample_mux_);
        out = latest_sample_;
        const bool valid = latest_sample_.valid;
        portEXIT_CRITICAL(&sample_mux_);

        return valid;
    }

    esp_err_t HX711::setGain(HX711Gain gain)
    {
        if (isRunning())
        {
            return ESP_ERR_INVALID_STATE;
        }

        gain_ = gain;
        return ESP_OK;
    }

    HX711Gain HX711::gain() const
    {
        return gain_;
    }

    bool HX711::readRawBlocking(int32_t& out, TickType_t timeout_ticks)
    {
        if (isRunning())
        {
            return false;
        }

        if (!waitUntilReady(timeout_ticks))
        {
            return false;
        }

        out = readRawSample();
        return true;
    }

    esp_err_t HX711::validatePins() const
    {
        if (sck_ == GPIO_NUM_NC || dout_ == GPIO_NUM_NC)
        {
            return ESP_ERR_INVALID_ARG;
        }

        if (sck_ == dout_)
        {
            return ESP_ERR_INVALID_ARG;
        }

        return ESP_OK;
    }

    esp_err_t HX711::configurePins()
    {
        gpio_config_t sck_cfg = {};
        sck_cfg.pin_bit_mask  = 1ULL << sck_;
        sck_cfg.mode          = GPIO_MODE_OUTPUT;
        sck_cfg.pull_up_en    = GPIO_PULLUP_DISABLE;
        sck_cfg.pull_down_en  = GPIO_PULLDOWN_DISABLE;
        sck_cfg.intr_type     = GPIO_INTR_DISABLE;

        ESP_RETURN_ON_ERROR(gpio_config(&sck_cfg), kHx711Tag, "SCK config failed");
        ESP_RETURN_ON_ERROR(gpio_set_level(sck_, 0), kHx711Tag, "SCK low failed");

        gpio_config_t dout_cfg = {};
        dout_cfg.pin_bit_mask  = 1ULL << dout_;
        dout_cfg.mode          = GPIO_MODE_INPUT;
        dout_cfg.pull_up_en    = GPIO_PULLUP_DISABLE;
        dout_cfg.pull_down_en  = GPIO_PULLDOWN_DISABLE;
        dout_cfg.intr_type     = GPIO_INTR_NEGEDGE;

        ESP_RETURN_ON_ERROR(gpio_config(&dout_cfg), kHx711Tag, "DOUT config failed");
        ESP_RETURN_ON_ERROR(gpio_intr_disable(dout_), kHx711Tag, "DOUT intr disable failed");

        return ESP_OK;
    }

    esp_err_t HX711::attachDataReadyInterrupts()
    {
        if (isr_attached_)
        {
            return ESP_OK;
        }

        ESP_RETURN_ON_ERROR(
            gpio_isr_handler_add(
                dout_,
                &detail::HX711Base::dataReadyIsr,
                static_cast<detail::HX711Base*>(this)),
            kHx711Tag,
            "gpio_isr_handler_add failed");

        ESP_RETURN_ON_ERROR(
            gpio_intr_enable(dout_),
            kHx711Tag,
            "gpio_intr_enable failed");

        isr_attached_ = true;
        return ESP_OK;
    }

    esp_err_t HX711::detachDataReadyInterrupts()
    {
        if (!isr_attached_)
        {
            return ESP_OK;
        }

        esp_err_t first_error = ESP_OK;

        esp_err_t err = gpio_intr_disable(dout_);
        if (err != ESP_OK && first_error == ESP_OK)
        {
            first_error = err;
        }

        err = gpio_isr_handler_remove(dout_);
        if (err != ESP_OK && first_error == ESP_OK)
        {
            first_error = err;
        }

        isr_attached_ = false;
        return first_error;
    }

    bool HX711::isReadyForRead() const
    {
        return gpio_get_level(dout_) == 0;
    }

    void HX711::acquireAndPublishSample()
    {
        AdcRawSample sample{};
        sample.t_us     = esp_timer_get_time();
        sample.raw      = readRawSample();
        sample.sequence = ++sequence_;
        sample.valid    = true;

        portENTER_CRITICAL(&sample_mux_);
        latest_sample_ = sample;
        portEXIT_CRITICAL(&sample_mux_);

        if (sampleQueue() != nullptr)
        {
            xQueueOverwrite(sampleQueue(), &sample);
        }
    }

    void HX711::resetSampleState()
    {
        if (sampleQueue() != nullptr)
        {
            xQueueReset(sampleQueue());
        }

        portENTER_CRITICAL(&sample_mux_);
        latest_sample_ = AdcRawSample{};
        sequence_ = 0;
        portEXIT_CRITICAL(&sample_mux_);
    }

    int32_t HX711::readRawSample()
    {
        uint32_t raw = 0;

        portENTER_CRITICAL(&read_mux_);

        for (uint8_t bit = 0; bit < kAdcBits; ++bit)
        {
            gpio_set_level(sck_, 1);
            esp_rom_delay_us(kBitDelayUs);

            raw = (raw << 1) |
                  static_cast<uint32_t>(gpio_get_level(dout_));

            gpio_set_level(sck_, 0);
            esp_rom_delay_us(kBitDelayUs);
        }

        const uint8_t extra_pulses = static_cast<uint8_t>(gain_);

        for (uint8_t pulse = 0; pulse < extra_pulses; ++pulse)
        {
            gpio_set_level(sck_, 1);
            esp_rom_delay_us(kBitDelayUs);
            gpio_set_level(sck_, 0);
            esp_rom_delay_us(kBitDelayUs);
        }

        portEXIT_CRITICAL(&read_mux_);

        return signExtend(raw, kAdcBits);
    }



    // ---------------------------------------------------------------------
    //                              HX711Group
    // ---------------------------------------------------------------------

    HX711Group::HX711Group(gpio_num_t sck_gpio,
                           const gpio_num_t* dout_gpios,
                           size_t channel_count,
                           HX711Gain gain)
        : detail::HX711Base(kHx711GroupTag, sizeof(AdcRawGroupSample))
        , sck_(sck_gpio)
        , channel_count_(channel_count)
        , gain_(gain)
    {
        const size_t copy_count =
            channel_count_ <= kMaxAdcGroupChannels
                ? channel_count_
                : kMaxAdcGroupChannels;

        for (size_t i = 0; i < copy_count; ++i)
        {
            dout_[i] = dout_gpios != nullptr ? dout_gpios[i] : GPIO_NUM_NC;
        }
    }

    HX711Group::~HX711Group()
    {
        stop();
    }

    esp_err_t HX711Group::init()
    {
        return detail::HX711Base::init();
    }

    esp_err_t HX711Group::start()
    {
        return detail::HX711Base::start();
    }

    esp_err_t HX711Group::stop()
    {
        return detail::HX711Base::stop();
    }

    bool HX711Group::isRunning() const
    {
        return detail::HX711Base::isRunning();
    }

    size_t HX711Group::channelCount() const
    {
        return channel_count_;
    }

    bool HX711Group::getSample(AdcRawGroupSample& out,
                               TickType_t timeout_ticks)
    {
        return receiveSample(&out, timeout_ticks);
    }

    bool HX711Group::getLatestSample(AdcRawGroupSample& out) const
    {
        portENTER_CRITICAL(&sample_mux_);
        out = latest_sample_;
        const bool valid = latest_sample_.valid;
        portEXIT_CRITICAL(&sample_mux_);

        return valid;
    }

    esp_err_t HX711Group::setGain(HX711Gain gain)
    {
        if (isRunning())
        {
            return ESP_ERR_INVALID_STATE;
        }

        gain_ = gain;
        return ESP_OK;
    }

    HX711Gain HX711Group::gain() const
    {
        return gain_;
    }

    bool HX711Group::readRawBlocking(int32_t* out,
                                     size_t out_count,
                                     TickType_t timeout_ticks)
    {
        if (out == nullptr || out_count < channel_count_)
        {
            return false;
        }

        if (isRunning())
        {
            return false;
        }

        if (!waitUntilReady(timeout_ticks))
        {
            return false;
        }

        readRawSamples(out);
        return true;
    }

    esp_err_t HX711Group::validatePins() const
    {
        if (sck_ == GPIO_NUM_NC)
        {
            return ESP_ERR_INVALID_ARG;
        }

        if (channel_count_ == 0 || channel_count_ > kMaxAdcGroupChannels)
        {
            return ESP_ERR_INVALID_ARG;
        }

        for (size_t i = 0; i < channel_count_; ++i)
        {
            if (dout_[i] == GPIO_NUM_NC)
            {
                return ESP_ERR_INVALID_ARG;
            }

            if (dout_[i] == sck_)
            {
                return ESP_ERR_INVALID_ARG;
            }

            for (size_t j = i + 1; j < channel_count_; ++j)
            {
                if (dout_[i] == dout_[j])
                {
                    return ESP_ERR_INVALID_ARG;
                }
            }
        }

        return ESP_OK;
    }

    esp_err_t HX711Group::configurePins()
    {
        gpio_config_t sck_cfg = {};
        sck_cfg.pin_bit_mask  = 1ULL << sck_;
        sck_cfg.mode          = GPIO_MODE_OUTPUT;
        sck_cfg.pull_up_en    = GPIO_PULLUP_DISABLE;
        sck_cfg.pull_down_en  = GPIO_PULLDOWN_DISABLE;
        sck_cfg.intr_type     = GPIO_INTR_DISABLE;

        ESP_RETURN_ON_ERROR(gpio_config(&sck_cfg), kHx711GroupTag, "SCK config failed");
        ESP_RETURN_ON_ERROR(gpio_set_level(sck_, 0), kHx711GroupTag, "SCK low failed");

        uint64_t dout_mask = 0;

        for (size_t i = 0; i < channel_count_; ++i)
        {
            dout_mask |= 1ULL << dout_[i];
        }

        gpio_config_t dout_cfg = {};
        dout_cfg.pin_bit_mask  = dout_mask;
        dout_cfg.mode          = GPIO_MODE_INPUT;
        dout_cfg.pull_up_en    = GPIO_PULLUP_DISABLE;
        dout_cfg.pull_down_en  = GPIO_PULLDOWN_DISABLE;
        dout_cfg.intr_type     = GPIO_INTR_NEGEDGE;

        ESP_RETURN_ON_ERROR(gpio_config(&dout_cfg), kHx711GroupTag, "DOUT config failed");

        for (size_t i = 0; i < channel_count_; ++i)
        {
            ESP_RETURN_ON_ERROR(
                gpio_intr_disable(dout_[i]),
                kHx711GroupTag,
                "DOUT intr disable failed");
        }

        return ESP_OK;
    }

    esp_err_t HX711Group::attachDataReadyInterrupts()
    {
        if (isr_attached_)
        {
            return ESP_OK;
        }

        for (size_t i = 0; i < channel_count_; ++i)
        {
            esp_err_t err = gpio_isr_handler_add(
                dout_[i],
                &detail::HX711Base::dataReadyIsr,
                static_cast<detail::HX711Base*>(this));

            if (err != ESP_OK)
            {
                detachDataReadyInterrupts();
                return err;
            }

            err = gpio_intr_enable(dout_[i]);
            if (err != ESP_OK)
            {
                detachDataReadyInterrupts();
                return err;
            }
        }

        isr_attached_ = true;
        return ESP_OK;
    }

    esp_err_t HX711Group::detachDataReadyInterrupts()
    {
        if (!isr_attached_)
        {
            return ESP_OK;
        }

        esp_err_t first_error = ESP_OK;

        for (size_t i = 0; i < channel_count_; ++i)
        {
            esp_err_t err = gpio_intr_disable(dout_[i]);
            if (err != ESP_OK && first_error == ESP_OK)
            {
                first_error = err;
            }

            err = gpio_isr_handler_remove(dout_[i]);
            if (err != ESP_OK && first_error == ESP_OK)
            {
                first_error = err;
            }
        }

        isr_attached_ = false;
        return first_error;
    }

    bool HX711Group::isReadyForRead() const
    {
        for (size_t i = 0; i < channel_count_; ++i)
        {
            if (gpio_get_level(dout_[i]) != 0)
            {
                return false;
            }
        }

        return true;
    }

    void HX711Group::acquireAndPublishSample()
    {
        AdcRawGroupSample sample{};
        sample.t_us          = esp_timer_get_time();
        sample.sequence      = ++sequence_;
        sample.channel_count = channel_count_;
        sample.valid         = true;

        readRawSamples(sample.raw);

        for (size_t i = 0; i < channel_count_; ++i)
        {
            sample.valid_mask |= static_cast<uint32_t>(1u << i);
        }

        portENTER_CRITICAL(&sample_mux_);
        latest_sample_ = sample;
        portEXIT_CRITICAL(&sample_mux_);

        if (sampleQueue() != nullptr)
        {
            xQueueOverwrite(sampleQueue(), &sample);
        }
    }

    void HX711Group::resetSampleState()
    {
        if (sampleQueue() != nullptr)
        {
            xQueueReset(sampleQueue());
        }

        portENTER_CRITICAL(&sample_mux_);
        latest_sample_ = AdcRawGroupSample{};
        sequence_ = 0;
        portEXIT_CRITICAL(&sample_mux_);
    }

    void HX711Group::readRawSamples(int32_t* out)
    {
        uint32_t raw[kMaxAdcGroupChannels] = {};

        portENTER_CRITICAL(&read_mux_);

        for (uint8_t bit = 0; bit < kAdcBits; ++bit)
        {
            gpio_set_level(sck_, 1);
            esp_rom_delay_us(kBitDelayUs);

            for (size_t ch = 0; ch < channel_count_; ++ch)
            {
                raw[ch] =
                    (raw[ch] << 1) |
                    static_cast<uint32_t>(gpio_get_level(dout_[ch]));
            }

            gpio_set_level(sck_, 0);
            esp_rom_delay_us(kBitDelayUs);
        }

        const uint8_t extra_pulses = static_cast<uint8_t>(gain_);

        for (uint8_t pulse = 0; pulse < extra_pulses; ++pulse)
        {
            gpio_set_level(sck_, 1);
            esp_rom_delay_us(kBitDelayUs);
            gpio_set_level(sck_, 0);
            esp_rom_delay_us(kBitDelayUs);
        }

        portEXIT_CRITICAL(&read_mux_);

        for (size_t ch = 0; ch < channel_count_; ++ch)
        {
            out[ch] = signExtend(raw[ch], kAdcBits);
        }
    }
}
