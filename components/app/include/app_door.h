#pragma once

#include <harp_c_app.h>

namespace DoorAppRegs
{
    constexpr uint8_t DOOR_POSITION_REL = 4;
    constexpr uint8_t DOOR_SPEED_REL = 5;

    constexpr uint8_t DOOR_POSITION = APP_REG_START_ADDRESS + DOOR_POSITION_REL;
    constexpr uint8_t DOOR_SPEED = APP_REG_START_ADDRESS + DOOR_SPEED_REL;

    constexpr size_t REGISTER_COUNT = 2;

    struct RegValues
    {
        volatile float R_DOOR_POSITION;
        volatile float R_DOOR_SPEED;
    };

    extern RegValues values;
    extern RegSpecs specs[REGISTER_COUNT];
    extern RegFnPair functions[REGISTER_COUNT];

    void update();
    void reset();

    void write_door_position(msg_t &msg);
    void write_door_speed(msg_t &msg);
}