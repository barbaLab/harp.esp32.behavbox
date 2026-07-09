#pragma once
#include <cstdint>
#include <harp_c_app.h>

/**
 * @file app_roi.h
 * @brief Harp register table for the 16-slot triangle ROI dwell-time engine.
 *
 * Each ROI is defined by three vertices (Ax,Ay), (Bx,By), (Cx,Cy) in platform
 * coordinates (mm).  Complex shapes are composed by meshing multiple triangles
 * — the host marks multiple ROIs as "belonging to the same zone" through its
 * own bookkeeping; the firmware treats each triangle independently.
 *
 * Point-in-triangle test uses the sign of barycentric cross products (integer-
 * free, valid for arbitrary (non-axis-aligned) triangles).
 *
 * Register map (relative to APP_REG_START_ADDRESS + ROI_REG_BASE_OFFSET):
 *
 *  +0  R_ROI_ENABLE     U16         RW    Bitmask — bit N enables triangle N (0-15).
 *  +1  R_ROI_AX         F32 x16     RW    Vertex A, X coordinate per triangle (mm).
 *  +2  R_ROI_AY         F32 x16     RW    Vertex A, Y coordinate per triangle (mm).
 *  +3  R_ROI_BX         F32 x16     RW    Vertex B, X coordinate per triangle (mm).
 *  +4  R_ROI_BY         F32 x16     RW    Vertex B, Y coordinate per triangle (mm).
 *  +5  R_ROI_CX         F32 x16     RW    Vertex C, X coordinate per triangle (mm).
 *  +6  R_ROI_CY         F32 x16     RW    Vertex C, Y coordinate per triangle (mm).
 *  +7  R_ROI_DWELL_MS   U16 x16     RW    Dwell threshold per triangle in ms.
 *  +8  R_ROI_STATE      U16         RO    Bitmask: bit N set while animal is inside triangle N.
 *  +9  R_ROI_EVENT      U8  x2      Event [triangle_index (0-15), event_type (0=enter,1=exit,2=dwell)].
 */

namespace RoiAppRegs
{
    using HarpCAppGlobal = ::HarpCApp;

    constexpr uint8_t kMaxRois = 16;

    // ── Relative offsets ─────────────────────────────────────────────────────
    constexpr uint8_t ROI_ENABLE_REL   =  0;
    constexpr uint8_t ROI_AX_REL       =  1;
    constexpr uint8_t ROI_AY_REL       =  2;
    constexpr uint8_t ROI_BX_REL       =  3;
    constexpr uint8_t ROI_BY_REL       =  4;
    constexpr uint8_t ROI_CX_REL       =  5;
    constexpr uint8_t ROI_CY_REL       =  6;
    constexpr uint8_t ROI_DWELL_MS_REL =  7;
    constexpr uint8_t ROI_STATE_REL    =  8;
    constexpr uint8_t ROI_EVENT_REL    =  9;

    enum class RoiEventType : uint8_t
    {
        Enter = 0,
        Exit  = 1,
        Dwell = 2,
    };

    // ── X-macro ──────────────────────────────────────────────────────────────
#define ROI_REGISTER_LIST(X, NS)                                                                                          \
    X(NS, values.R_ROI_ENABLE,   reg_type_t::U16,   read_roi_enable,  write_roi_enable)                                  \
    X(NS, values.R_ROI_AX,       reg_type_t::U16,   read_roi_vertex,  write_roi_vertex)                                  \
    X(NS, values.R_ROI_AY,       reg_type_t::U16,   read_roi_vertex,  write_roi_vertex)                                  \
    X(NS, values.R_ROI_BX,       reg_type_t::U16,   read_roi_vertex,  write_roi_vertex)                                  \
    X(NS, values.R_ROI_BY,       reg_type_t::U16,   read_roi_vertex,  write_roi_vertex)                                  \
    X(NS, values.R_ROI_CX,       reg_type_t::U16,   read_roi_vertex,  write_roi_vertex)                                  \
    X(NS, values.R_ROI_CY,       reg_type_t::U16,   read_roi_vertex,  write_roi_vertex)                                  \
    X(NS, values.R_ROI_DWELL_MS, reg_type_t::U16,   read_roi_dwell,   write_roi_dwell)                                   \
    X(NS, values.R_ROI_STATE,    reg_type_t::U16,   read_roi_state,   HarpCAppGlobal::write_to_read_only_reg_error)       \
    X(NS, values.R_ROI_EVENT,    reg_type_t::U8,    read_roi_event,   HarpCAppGlobal::write_to_read_only_reg_error)

#define COUNT_ONE(ns, name, type, rd, wr) +1
constexpr std::size_t REGISTERCOUNT = 0 ROI_REGISTER_LIST(COUNT_ONE, ROIAppRegs);
#undef COUNT_ONE

#pragma pack(push, 1)
    struct RegValues
    {
        volatile uint16_t R_ROI_ENABLE;
        volatile uint16_t    R_ROI_AX[kMaxRois];  ///< Vertex A, X
        volatile uint16_t    R_ROI_AY[kMaxRois];  ///< Vertex A, Y
        volatile uint16_t    R_ROI_BX[kMaxRois];  ///< Vertex B, X
        volatile uint16_t    R_ROI_BY[kMaxRois];  ///< Vertex B, Y
        volatile uint16_t    R_ROI_CX[kMaxRois];  ///< Vertex C, X
        volatile uint16_t    R_ROI_CY[kMaxRois];  ///< Vertex C, Y
        volatile uint16_t R_ROI_DWELL_MS[kMaxRois];
        volatile uint16_t R_ROI_STATE;
        volatile uint8_t  R_ROI_EVENT[2];       ///< [0]=triangle_index, [1]=RoiEventType
    };
#pragma pack(pop)

    extern RegValues values;

    void init();
    void reset();

    /**
     * @brief Advance the ROI engine with a fresh position estimate.
     * @param x_mm   Estimated X in mm.
     * @param y_mm   Estimated Y in mm.
     * @param dt_ms  Time elapsed since the previous call (ms).
     */
    void on_new_position(float x_mm, float y_mm, float dt_ms);

    void write_roi_enable(msg_t &msg);
    void write_roi_vertex(msg_t &msg);
    void write_roi_dwell(msg_t &msg);

    void read_roi_enable(uint8_t address);
    void read_roi_vertex(uint8_t address);
    void read_roi_dwell(uint8_t address);
    void read_roi_state(uint8_t address);
    void read_roi_event(uint8_t address);

} // namespace RoiAppRegs
