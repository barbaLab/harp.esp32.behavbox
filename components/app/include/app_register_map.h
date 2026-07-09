// app_register_map.h
#pragma once

#include <cstddef>
#include <cstdint>

#include "app_door.h"
#include "app_statusLED.h"
#include "app_localizer.h"
#include "app_roi.h"
#include "core_registers.h"

namespace AppRegisterMap {

// Module order is defined here, once.
constexpr std::size_t StatusLedBaseOffset   = 0;
constexpr std::size_t DoorBaseOffset        = StatusLedBaseOffset + StatusLedAppRegs::REGISTERCOUNT;
constexpr std::size_t LocalizerBaseOffset   = DoorBaseOffset + DoorAppRegs::REGISTERCOUNT;
constexpr std::size_t RoiBaseOffset         = LocalizerBaseOffset + LocalizerAppRegs::REGISTERCOUNT;

// Total number of app registers, relative to APPREGSTARTADDRESS.
constexpr std::size_t TotalRegisterCount    = RoiBaseOffset + 
                                                RoiAppRegs::REGISTERCOUNT;

// Absolute Harp addresses, if you want them here too.
constexpr uint8_t StatusLedBaseAddress =
    APP_REG_START_ADDRESS + static_cast<uint8_t>(StatusLedBaseOffset); // 37
constexpr uint8_t DoorBaseAddress =
    APP_REG_START_ADDRESS + static_cast<uint8_t>(DoorBaseOffset); // 37 + 4 = 41
constexpr uint8_t LocalizerBaseAddress =
    APP_REG_START_ADDRESS + static_cast<uint8_t>(LocalizerBaseOffset); // 37 + 6 = 43
constexpr uint8_t RoiBaseAddress =
    APP_REG_START_ADDRESS + static_cast<uint8_t>(RoiBaseOffset); // 37 + 11 = 48

// ── Combined register map list ───────────────────────────────────────────────
// Module order is defined here once; consumers can expand the full register
// list by passing a single entry macro.
#define APP_REGISTER_LIST(X)                     \
    LED_REGISTER_LIST(X, StatusLedAppRegs)       \
    DOOR_REGISTER_LIST(X, DoorAppRegs)           \
    LOCALIZER_REGISTER_LIST(X, LocalizerAppRegs) \
    ROI_REGISTER_LIST(X, RoiAppRegs)

} // namespace AppRegisterMap