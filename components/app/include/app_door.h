#pragma once

#include <cstdint>
#include <harp_c_app.h>

namespace DoorAppRegs
{
    using HarpCAppGlobal = ::HarpCApp;

    // Relative register offsets
    constexpr uint8_t DOOR_POSITION_REL     = 0;
    constexpr uint8_t DOOR_SPEED_REL        = 1;

    #define DOOR_REGISTER_LIST(X, NS)                                                                                       \
    X(NS, values.R_DOOR_POSITION,   reg_type_t::Float,    HarpCAppGlobal::read_reg_generic,   write_door_position,  true)   \
    X(NS, values.R_DOOR_SPEED,      reg_type_t::Float,    HarpCAppGlobal::read_reg_generic,   write_door_speed,     true)

    #define COUNT_ONE(ns, name, type, rd, wr, is_volatile) +1
    constexpr std::size_t REGISTERCOUNT = 0 DOOR_REGISTER_LIST(COUNT_ONE, DoorAppRegs);
    #undef COUNT_ONE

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