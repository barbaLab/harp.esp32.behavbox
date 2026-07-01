#pragma once

#include <harp_c_app.h>

#ifndef DOOR_REG_BASE_OFFSET
    #define DOOR_REG_BASE_OFFSET 4
#endif

namespace DoorAppRegs
{
    using HarpCAppGlobal = ::HarpCApp;

    // Relative register offsets
    constexpr uint8_t DOOR_POSITION_REL     = DOOR_REG_BASE_OFFSET + 0;
    constexpr uint8_t DOOR_SPEED_REL        = DOOR_REG_BASE_OFFSET + 1;

    // Absolute Harp addresses
    constexpr uint8_t DOOR_POSITION         = APP_REG_START_ADDRESS + DOOR_POSITION_REL;
    constexpr uint8_t DOOR_SPEED            = APP_REG_START_ADDRESS + DOOR_SPEED_REL;

    constexpr size_t REGISTER_COUNT         = 2;

    #define DOOR_REGISTER_LIST(X, NS)                                                                                    \
    X(NS, values.R_DOOR_POSITION,   reg_type_t::Float,    HarpCAppGlobal::read_reg_generic,   write_door_position)   \
    X(NS, values.R_DOOR_SPEED,      reg_type_t::Float,    HarpCAppGlobal::read_reg_generic,   write_door_speed)

    #pragma pack(push, 1)
        struct RegValues
        {
            volatile float R_DOOR_POSITION;
            volatile float R_DOOR_SPEED;
        };
    #pragma pack(pop)

    extern RegValues values;

    void update();
    void reset();

    void write_door_position(msg_t &msg);
    void write_door_speed(msg_t &msg);
}