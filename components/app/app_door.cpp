#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "app_door.h"
#include "esp_log.h"
#include "esp_err.h"
#include "servo.h"
#include "controller.h"

namespace DoorAppRegs
{
    using enum reg_type_t;

    namespace
    {
        constexpr char kTag[] = "app:door";

        constexpr float kDefaultPosition = 0.0f;    // percentage open (0-100)
        constexpr float kDefaultSpeed = 50.0f;      // millimeters per second
        constexpr float kMinPosition = 0.0f;        // minimum door position in millimeters
        constexpr float kMaxPosition = 90.0f;       // maximum door position in millimeters
        constexpr float kDoorGearDiameter = 30.8f;  // diameter of the gear attached to the servo, in millimeters

        float get_position_to_angle_factor(float doorGearDiameter)
        {
            return 360.0f / (3.14159f * doorGearDiameter);
        }

        Servo kDoorServo(GPIO_NUM_14);
        ServoController kDoorController(kDoorServo,
                                        kDefaultPosition * get_position_to_angle_factor(kDoorGearDiameter),     // initial angle
                                        0.5 * kDefaultSpeed * get_position_to_angle_factor(kDoorGearDiameter)); // default speed deg/s

        void on_complete_task(void *arg)
        {
            while (true)
            {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

                ESP_LOGI(kTag, "Door movement completed (%.2f%% open)", values.R_DOOR_POSITION);
                HarpCore::send_harp_reply(EVENT, DOOR_POSITION);
            }
        }
    }

    RegValues values
    {
        .R_DOOR_POSITION    = kDefaultPosition,
        .R_DOOR_SPEED       = kDefaultSpeed,
    };

    RegSpecs specs[REGISTER_COUNT] =
    {
        {(uint8_t *)&values.R_DOOR_POSITION, sizeof(values.R_DOOR_POSITION), Float},
        {(uint8_t *)&values.R_DOOR_SPEED, sizeof(values.R_DOOR_SPEED), Float},
    };

    RegFnPair functions[REGISTER_COUNT] =
    {
        {&HarpCore::read_reg_generic, &write_door_position},
        {&HarpCore::read_reg_generic, &write_door_speed},
    };

    void update()
    {
    }

    void reset()
    {
        kDoorServo.init();
        kDoorServo.set_angle(kDoorController.current_angle());

        TaskHandle_t onCompleteTaskHandle = nullptr;
        xTaskCreate(
            on_complete_task,
            "door_on_complete_task",
            4096,
            nullptr,
            5,
            &onCompleteTaskHandle
        );

        kDoorController.set_completion_task(onCompleteTaskHandle);
        TimerHandle_t timer = xTimerCreate(
            "servo_update",
            pdMS_TO_TICKS(10),  // FIXME: 5 does not work, as it is rounded to 0 and timer > 0 is required
            pdTRUE,             // periodic
            &kDoorController,   // timer ID is pointer to controller
            [](TimerHandle_t timer)
            {
                auto* controller = static_cast<ServoController*>(pvTimerGetTimerID(timer));
                controller->update();
            }
        );
        xTimerStart(timer, 0);
    }

    void write_door_position(msg_t &msg)
    {
        if (msg.header.payload_type != reg_type_t::Float || msg.header.payload_length() != 4)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        float new_position = *((float*)msg.payload) * 0.5 * (kMaxPosition - kMinPosition) / 100 + 0.5 * kMinPosition; // Convert back to absolute position in mm
        if (new_position < 0.5 * kMinPosition || new_position > 0.5 * kMaxPosition)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        float new_angle = new_position * get_position_to_angle_factor(kDoorGearDiameter); // Convert to angle in degrees

        esp_err_t err = kDoorController.move_to(new_angle, 0.5 * values.R_DOOR_SPEED * get_position_to_angle_factor(kDoorGearDiameter), false);
        if (err == ESP_OK)
        {
            ESP_LOGI(kTag,
                     "Moving door from %.2f%% to %.2f%% open (%.2f mm, %.2f deg)",
                     values.R_DOOR_POSITION,
                     *((float*)msg.payload),
                     2 * new_position,
                     new_angle);
            values.R_DOOR_POSITION = *((float*)msg.payload);
            HarpCore::send_harp_reply(WRITE, msg.header.address);
        }
        else if (err == ESP_ERR_NOT_FINISHED)
        {
            // The servo is busy, but the command was ignored due to override_target=false.
            // We still want to acknowledge the write, but we don't change the position register.
            HarpCore::send_harp_reply(WRITE, msg.header.address);
        }
        else
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
        }
    }

    void write_door_speed(msg_t &msg)
    {
        if (msg.header.payload_type != reg_type_t::Float || msg.header.payload_length() != 4)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        float new_speed = *((float*)msg.payload);
        if (new_speed < 0.0f)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        ESP_LOGI(kTag, "Set door speed to %.2f mm/s", new_speed);
        values.R_DOOR_SPEED = new_speed;
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }
}