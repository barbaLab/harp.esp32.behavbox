#pragma once

# include <harp_c_app.h>

static constexpr uint8_t LOCALIZER_CONFIG_ENABLE_MASK                       = 0x01;
static constexpr uint8_t LOCALIZER_CONFIG_STREAM_POSITION_MASK              = 1u << 1;
static constexpr uint8_t LOCALIZER_CONFIG_STREAM_WEIGHT_MASK                = 1u << 2;
static constexpr uint8_t LOCALIZER_CONFIG_ENABLE_ROI_MASK                   = 1u << 3;
static constexpr uint8_t LOCALIZER_CONFIG_NO_WEIGHT_POLICY_MASK             = 1u << 4 | 1u << 5;

static constexpr uint8_t LOCALIZER_CONFIG_NO_WEIGHT_POLICY_IGNORE_MASK      = 0u << 4 | 0u << 5;
static constexpr uint8_t LOCALIZER_CONFIG_NO_WEIGHT_POLICY_HOLD_LAST_MASK   = 1u << 4 | 0u << 5;
static constexpr uint8_t LOCALIZER_CONFIG_NO_WEIGHT_POLICY_INVALIDATE_MASK  = 0u << 4 | 1u << 5;

namespace LocalizerAppRegs
{
    using HarpCAppGlobal = ::HarpCApp;

    // Relative register offsets
    constexpr uint8_t LOCALIZER_CONFIG_REL          = 0;
    constexpr uint8_t LOCALIZER_POSITION_REL        = 1;
    constexpr uint8_t LOCALIZER_WEIGHT_REL          = 2;
    constexpr uint8_t LOCALIZER_MIN_WEIGHT_REL      = 3;
    constexpr uint8_t LOCALIZER_FILTER_ALPHA_REL    = 4;

    #define LOCALIZER_REGISTER_LIST(X, NS)                                                                                                                          \
    X(NS, values.R_LOCALIZER_CONFIG,        reg_type_t::U8,         HarpCAppGlobal::read_reg_generic,       write_localizer_config,                         false)  \
    X(NS, values.R_LOCALIZER_POSITION,      reg_type_t::Float,      HarpCAppGlobal::read_reg_generic,       HarpCAppGlobal::write_to_read_only_reg_error,   true )  \
    X(NS, values.R_LOCALIZER_WEIGHT,        reg_type_t::Float,      HarpCAppGlobal::read_reg_generic,       HarpCAppGlobal::write_to_read_only_reg_error,   true )  \
    X(NS, values.R_LOCALIZER_MIN_WEIGHT,    reg_type_t::Float,      HarpCAppGlobal::read_reg_generic,       write_min_weight,                               false)  \
    X(NS, values.R_LOCALIZER_FILTER_ALPHA,  reg_type_t::Float,      HarpCAppGlobal::read_reg_generic,       write_filter_alpha,                             false)

    #define COUNT_ONE(ns, name, type, rd, wr, is_volatile) +1
    constexpr std::size_t REGISTERCOUNT = 0 LOCALIZER_REGISTER_LIST(COUNT_ONE, LocalizerAppRegs);
    #undef COUNT_ONE


    #pragma pack(push, 1)
        struct RegValues
        {
            volatile uint8_t R_LOCALIZER_CONFIG;
            volatile float R_LOCALIZER_POSITION[2];
            volatile float R_LOCALIZER_WEIGHT;
            volatile float R_LOCALIZER_MIN_WEIGHT;
            volatile float R_LOCALIZER_FILTER_ALPHA;
        };
    #pragma pack(pop)

    extern RegValues values;

    void update();
    void reset();

    void write_localizer_config(msg_t &msg);
    void write_min_weight(msg_t &msg);
    void write_filter_alpha(msg_t &msg);
}