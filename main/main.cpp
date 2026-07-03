#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <esp_log.h>

#include <harp_c_app.h>
#include <harp_core.h>
#include <harp_synchronizer.h>

#include "app_statusLED.h"
#include "app_door.h"
#include "app_localizer.h"

namespace
{
    constexpr char          kMainLogTag[]       = "main";

    constexpr uint16_t      kWhoAmI             = 0x0001;
    constexpr uint8_t       kHwVersionMajor     = 1;
    constexpr uint8_t       kHwVersionMinor     = 0;
    constexpr uint8_t       kFwVersionMajor     = 0;
    constexpr uint8_t       kFwVersionMinor     = 1;
    constexpr char          kDeviceName[]       = "Behaviour Box";
    constexpr uint8_t       kTag[]              = "BBox";

    constexpr bool          kEnableUartSync     = false;
    constexpr uart_port_t   kSyncUartPort       = UART_NUM_1;
    constexpr uint8_t       kSyncUartRxPin      = 4;

    constexpr uint32_t      kHarpTaskStackWords = 4096;
    constexpr UBaseType_t   kHarpTaskPriority   = 8;
    constexpr BaseType_t    kHarpTaskCore       = 0;

    constexpr uint32_t      kAppTaskStackWords = 4096;
    constexpr UBaseType_t   kAppTaskPriority   = 5;
    constexpr BaseType_t    kAppTaskCore       = 1;

    constexpr size_t        kTotalRegCount     = StatusLedAppRegs::REGISTER_COUNT +
                                                 DoorAppRegs::REGISTER_COUNT +
                                                 LocalizerAppRegs::REGISTER_COUNT;

    #define SPEC_ENTRY(NS, FIELD, TYPE, READ_FN, WRITE_FN) \
        { reinterpret_cast<volatile uint8_t *>(&(NS::FIELD)), \
        static_cast<uint8_t>(sizeof(NS::FIELD)), \
        TYPE },

        static RegSpecs g_app_specs[kTotalRegCount] = {
            STATUSLED_REGISTER_LIST(SPEC_ENTRY,  StatusLedAppRegs)
            DOOR_REGISTER_LIST(SPEC_ENTRY,  DoorAppRegs)
            LOCALIZER_REGISTER_LIST(SPEC_ENTRY,  LocalizerAppRegs)
        };
    #undef SPEC_ENTRY

    #define FN_ENTRY(NS, FIELD, TYPE, READ_FN, WRITE_FN) \
        { NS::READ_FN, NS::WRITE_FN },

        static RegFnPair g_app_fns[kTotalRegCount] = {
            STATUSLED_REGISTER_LIST(FN_ENTRY,  StatusLedAppRegs)
            DOOR_REGISTER_LIST(FN_ENTRY,  DoorAppRegs)
            LOCALIZER_REGISTER_LIST(FN_ENTRY,  LocalizerAppRegs)
        };
    #undef FN_ENTRY

    void app_update()
    {
        StatusLedAppRegs::update();
        // DoorAppRegs::update();
        // LocalizerAppRegs::update();
    }

    void app_reset()
    {
        StatusLedAppRegs::reset();
        DoorAppRegs::reset();
        LocalizerAppRegs::reset();
    }

    void harp_task(void *)
    {
        while (true)
        {
            HarpCApp::instance().run();
            vTaskDelay(1);
        }
    }

    void app_task(void *)
    {
        while (true)
        {
            app_update();
            vTaskDelay(1);
        }
    }

}

extern "C" void app_main(void)
{
    ESP_LOGI(kMainLogTag, "Reset reason: %d  Cores: %d",
             static_cast<int>(esp_reset_reason()),
             static_cast<int>(portNUM_PROCESSORS));
    
    app_reset();

    HarpCApp::init(
        kWhoAmI,
        kHwVersionMajor, kHwVersionMinor,
        kFwVersionMajor, kFwVersionMinor,
        kDeviceName,
        kTag,
        nullptr, //app register values owned per-module
        g_app_specs,
        g_app_fns,
        kTotalRegCount,
        &app_update,
        &app_reset);

    if (kEnableUartSync)
    {
        auto &sync = HarpSynchronizer::init(kSyncUartPort, kSyncUartRxPin);
        HarpCore::set_synchronizer(&sync);
        ESP_LOGI(kMainLogTag, "UART synchronizer enabled on uart=%d rx_pin=%u",
                 static_cast<int>(kSyncUartPort), static_cast<unsigned>(kSyncUartRxPin));
    }

    const BaseType_t harp_task_ok = xTaskCreatePinnedToCore(
        harp_task,
        "harp_task",
        kHarpTaskStackWords,
        nullptr,
        kHarpTaskPriority,
        nullptr,
        kHarpTaskCore);

    const BaseType_t app_task_ok = xTaskCreatePinnedToCore(
        app_task,
        "app_task",
        kAppTaskStackWords,
        nullptr,
        kAppTaskPriority,
        nullptr,
        kAppTaskCore);

    if (harp_task_ok != pdPASS || app_task_ok != pdPASS)
    {
        ESP_LOGE(kMainLogTag, "Failed to create tasks: harp=%d app=%d",
                 static_cast<int>(harp_task_ok), static_cast<int>(app_task_ok));
        while (true)
        {
            vTaskDelay(portMAX_DELAY);
        }
    }

    vTaskDelete(nullptr);
}
