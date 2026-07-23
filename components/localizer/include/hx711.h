#pragma once

#include <stddef.h>
#include <stdint.h>

#include "igeneric_adc.h"

#include "driver/gpio.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace localizer
{
    // The uint8_t values for the HX711 gain select are the number of
    // extra clock pulses to send after reading the 24-bit sample.
    enum class HX711Gain : uint8_t
    {
        ChannelA_128 = 1,
        ChannelB_32  = 2,
        ChannelA_64  = 3
    };

    namespace detail
    {
        // -----------------------------------------------------------------
        //                           HX711Base
        // -----------------------------------------------------------------

        /**
         * @brief Internal RTOS/lifecycle engine for HX711-style drivers.
         *
         * This class contains the shared asynchronous acquisition machinery:
         * task lifecycle, ISR-safe task notification, startup/shutdown
         * synchronization, queue allocation, and stop/start coordination.
         *
         * It intentionally does not know how many channels exist or how a raw
         * sample is read. Derived classes provide those details.
         */
        class HX711Base
        {
        protected:
            HX711Base(const char* tag, size_t queue_item_size);
            virtual ~HX711Base();

            esp_err_t init();
            esp_err_t start();
            esp_err_t stop();

            bool isRunning() const;

            bool receiveSample(void* out, TickType_t timeout_ticks);
            QueueHandle_t sampleQueue() const;

            bool waitUntilReady(TickType_t timeout_ticks) const;

            static int32_t signExtend(uint32_t value, uint8_t bits);

            static void IRAM_ATTR dataReadyIsr(void* arg);

        private:
            static void acquisitionTaskEntry(void* arg);
            void runAcquisitionLoop();

            void clearSyncSemaphores();
            void releaseResources();

        protected:
            virtual esp_err_t validatePins() const = 0;
            virtual esp_err_t configurePins() = 0;

            virtual esp_err_t attachDataReadyInterrupts() = 0;
            virtual esp_err_t detachDataReadyInterrupts() = 0;

            virtual bool isReadyForRead() const = 0;
            virtual void acquireAndPublishSample() = 0;
            virtual void resetSampleState() = 0;

        protected:
            const char* tag_;

            bool initialized_    = false;
            bool running_        = false;
            bool stop_requested_ = false;

            TaskHandle_t      task_handle_  = nullptr;
            QueueHandle_t     sample_queue_ = nullptr;
            SemaphoreHandle_t started_sem_  = nullptr;
            SemaphoreHandle_t stopped_sem_  = nullptr;

            mutable portMUX_TYPE state_mux_ = portMUX_INITIALIZER_UNLOCKED;
            portMUX_TYPE         read_mux_  = portMUX_INITIALIZER_UNLOCKED;

            uint32_t sequence_ = 0;

            static constexpr uint8_t     kAdcBits            = 24;
            static constexpr size_t      kQueueLength        = 1;
            static constexpr TickType_t  kNotifyTimeoutTicks = pdMS_TO_TICKS(100);
            static constexpr TickType_t  kStartSyncTimeout   = pdMS_TO_TICKS(250);
            static constexpr TickType_t  kStopJoinTimeout    = pdMS_TO_TICKS(500);

            static constexpr uint32_t    kTaskStackWords     = 4096;
            static constexpr UBaseType_t kTaskPriority       = configMAX_PRIORITIES - 3;
            static constexpr BaseType_t  kTaskCore           = tskNO_AFFINITY;
            static constexpr uint32_t    kBitDelayUs         = 1;

        private:
            size_t queue_item_size_;
        };
    }

    // ---------------------------------------------------------------------
    //                               HX711
    // ---------------------------------------------------------------------

    /**
     * @brief Single HX711 asynchronous raw ADC driver.
     *
     * Use this class when one HX711 has its own dedicated SCK and DOUT line.
     * If multiple HX711 devices share the same SCK pin, use HX711Group.
     */
    class HX711 : public IGenericADC, private detail::HX711Base
    {
    public:
        HX711(gpio_num_t sck_gpio,
              gpio_num_t dout_gpio,
              HX711Gain  gain = HX711Gain::ChannelA_128);

        ~HX711() override;

        esp_err_t init() override;
        esp_err_t start() override;
        esp_err_t stop() override;

        bool isRunning() const override;

        bool getSample(AdcRawSample& out, TickType_t timeout_ticks) override;
        bool getLatestSample(AdcRawSample& out) const override;

        esp_err_t setGain(HX711Gain gain);
        HX711Gain gain() const;

        /**
         * @brief Blocking raw read.
         *
         * Can only be used while asynchronous acquisition is stopped.
         */
        bool readRawBlocking(int32_t& out, TickType_t timeout_ticks);

    private:
        esp_err_t validatePins() const override;
        esp_err_t configurePins() override;

        esp_err_t attachDataReadyInterrupts() override;
        esp_err_t detachDataReadyInterrupts() override;

        bool isReadyForRead() const override;
        void acquireAndPublishSample() override;
        void resetSampleState() override;

        int32_t readRawSample();

    private:
        gpio_num_t sck_;
        gpio_num_t dout_;
        HX711Gain  gain_;

        bool isr_attached_ = false;

        mutable portMUX_TYPE sample_mux_ = portMUX_INITIALIZER_UNLOCKED;
        AdcRawSample latest_sample_{};
    };

    // ---------------------------------------------------------------------
    //                             HX711Group
    // ---------------------------------------------------------------------

    /**
     * @brief Parallel acquisition driver for multiple HX711 devices.
     *
     * Use this class when N HX711 ADCs share the same SCK clock line and each
     * device exposes an independent DOUT pin. All channels are sampled in
     * parallel using the same 24-bit clock transaction.
     */
    class HX711Group : public IGenericADCGroup, private detail::HX711Base
    {
    public:
        HX711Group(gpio_num_t sck_gpio,
                   const gpio_num_t* dout_gpios,
                   size_t channel_count,
                   HX711Gain gain = HX711Gain::ChannelA_128);

        ~HX711Group();

        esp_err_t init();
        esp_err_t start();
        esp_err_t stop();

        bool isRunning() const;

        size_t channelCount() const;

        bool getSample(AdcRawGroupSample& out, TickType_t timeout_ticks);
        bool getLatestSample(AdcRawGroupSample& out) const;

        esp_err_t setGain(HX711Gain gain);
        HX711Gain gain() const;

        /**
         * @brief Blocking raw read of all channels.
         *
         * Can only be used while asynchronous acquisition is stopped.
         */
        bool readRawBlocking(int32_t* out,
                             size_t out_count,
                             TickType_t timeout_ticks);

    private:
        esp_err_t validatePins() const override;
        esp_err_t configurePins() override;

        esp_err_t attachDataReadyInterrupts() override;
        esp_err_t detachDataReadyInterrupts() override;

        bool isReadyForRead() const override;
        void acquireAndPublishSample() override;
        void resetSampleState() override;

        void readRawSamples(int32_t* out);

    private:
        gpio_num_t sck_;
        gpio_num_t dout_[kMaxAdcGroupChannels] = {};
        size_t     channel_count_ = 0;
        HX711Gain  gain_;

        bool isr_attached_ = false;

        mutable portMUX_TYPE sample_mux_ = portMUX_INITIALIZER_UNLOCKED;
        AdcRawGroupSample latest_sample_{};
    };
}