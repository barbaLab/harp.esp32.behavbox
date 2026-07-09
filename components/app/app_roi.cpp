#include "app_roi.h"
#include "app_register_map.h"
#include "app_localizer.h"

#include <esp_log.h>
#include <cstring>
#include <cmath>
#include <cstdint>


// ============================================================================
// Triangle ROI engine
//
// Point-in-triangle test (sign-of-cross-product / barycentric method)
// ============================================================================
//
// Given triangle A-B-C and query point P, compute three signed areas:
//
//   d0 = (P - A) × (B - A)
//   d1 = (P - B) × (C - B)
//   d2 = (P - C) × (A - C)
//
// Where × denotes the 2-D cross product (scalar):
//   (u,v) × (s,t) = u*t - v*s
//
// P is inside (or on the boundary of) the triangle when all three values share
// the same sign (all ≥ 0 or all ≤ 0), regardless of winding order.
//
// Cost: 6 multiplications, 9 additions, 3 comparisons — no division, no sqrt,
// no branch-heavy bounding-box pre-check needed at this scale (16 triangles).
// ============================================================================

namespace RoiAppRegs
{
    // ── Absolute Harp addresses ───────────────────────────────────────────────
    constexpr uint8_t ROI_ENABLE   = AppRegisterMap::RoiBaseAddress + ROI_ENABLE_REL;
    constexpr uint8_t ROI_AX       = AppRegisterMap::RoiBaseAddress + ROI_AX_REL;
    constexpr uint8_t ROI_AY       = AppRegisterMap::RoiBaseAddress + ROI_AY_REL;
    constexpr uint8_t ROI_BX       = AppRegisterMap::RoiBaseAddress + ROI_BX_REL;
    constexpr uint8_t ROI_BY       = AppRegisterMap::RoiBaseAddress + ROI_BY_REL;
    constexpr uint8_t ROI_CX       = AppRegisterMap::RoiBaseAddress + ROI_CX_REL;
    constexpr uint8_t ROI_CY       = AppRegisterMap::RoiBaseAddress + ROI_CY_REL;
    constexpr uint8_t ROI_DWELL_MS = AppRegisterMap::RoiBaseAddress + ROI_DWELL_MS_REL;
    constexpr uint8_t ROI_STATE    = AppRegisterMap::RoiBaseAddress + ROI_STATE_REL;
    constexpr uint8_t ROI_EVENT    = AppRegisterMap::RoiBaseAddress + ROI_EVENT_REL;

    namespace
    {
        constexpr char kTag[] = "app_roi";

        struct RoiRuntime
        {
            bool  inside;           ///< Animal was inside on the previous tick.
            float dwell_accum_ms;   ///< Accumulated continuous dwell time (ms).
            bool  dwell_fired;      ///< Dwell event already emitted for this visit.
        };

        static RoiRuntime s_rt[kMaxRois] = {};

        // ── Point-in-triangle ─────────────────────────────────────────────────
        /**
         * @brief Returns true when (px, py) is inside or on the boundary of
         *        triangle (ax,ay)-(bx,by)-(cx,cy).
         *
         * Works for both CW and CCW vertex ordering.
         */
        inline bool point_in_triangle(float px, float py,
                                      float ax, float ay,
                                      float bx, float by,
                                      float cx, float cy)
        {
            // Signed "area" of each sub-triangle (not scaled by ½ — sign is all we need)
            const float d0 = (px - ax) * (by - ay) - (py - ay) * (bx - ax);
            const float d1 = (px - bx) * (cy - by) - (py - by) * (cx - bx);
            const float d2 = (px - cx) * (ay - cy) - (py - cy) * (ax - cx);

            const bool has_neg = (d0 < 0.0f) || (d1 < 0.0f) || (d2 < 0.0f);
            const bool has_pos = (d0 > 0.0f) || (d1 > 0.0f) || (d2 > 0.0f);

            // Inside if all the same sign (mixed signs ⇒ outside)
            return !(has_neg && has_pos);
        }

        // ── Helpers ───────────────────────────────────────────────────────────
        inline void fire_event(uint8_t roi_index, RoiEventType type)
        {
            values.R_ROI_EVENT[0] = roi_index;
            values.R_ROI_EVENT[1] = static_cast<uint8_t>(type);
            if (LocalizerAppRegs::values.R_LOCALIZER_CONFIG & LOCALIZER_CONFIG_ENABLE_ROI_MASK)
                HarpCore::send_harp_reply(EVENT, ROI_EVENT);
        }

        inline void send_write_error(uint8_t addr)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, addr);
        }

        /**
         * @brief Validate a full 16-element float array write (64 bytes).
         * Each vertex coordinate register is a flat array of kMaxRois floats.
         */
        inline bool check_float_array(msg_t &msg)
        {
            return msg.header.payload_type == reg_type_t::Float
                && msg.header.payload_length() == kMaxRois * sizeof(float);
        }

        inline bool check_u16_scalar(msg_t &msg)
        {
            return msg.header.payload_type == reg_type_t::U16
                && msg.header.payload_length() >= sizeof(uint16_t);
        }

        inline bool check_u16_array(msg_t &msg)
        {
            ESP_LOGD(kTag, "check_u16_array: payload_type=%u, payload_length=%u",
                     static_cast<unsigned>(msg.header.payload_type),
                     static_cast<unsigned>(msg.header.payload_length()));
            return msg.header.payload_type == reg_type_t::U16;
                // && msg.header.payload_length() == kMaxRois * sizeof(uint16_t);
        }
    } // anonymous

    // ── Register storage ─────────────────────────────────────────────────────
    RegValues values{};   // zero-init; all ROIs disabled, all vertices at origin

    // ── Lifecycle ─────────────────────────────────────────────────────────────
    void init()
    {
        memset(&values, 0, sizeof(values));
        memset(s_rt,    0, sizeof(s_rt));
        ESP_LOGI(kTag, "Triangle ROI engine init — %u slots", static_cast<unsigned>(kMaxRois));
    }

    void reset()
    {
        memset(&values, 0, sizeof(values));
        memset(s_rt,    0, sizeof(s_rt));
    }

    // ── Hot path ─────────────────────────────────────────────────────────────
    void on_new_position(float x_mm, float y_mm, float dt_ms)
    {
        uint16_t new_state = 0;
        uint16_t mask      = values.R_ROI_ENABLE;

        while (mask)
        {
            const uint8_t i = static_cast<uint8_t>(__builtin_ctz(mask));
            mask &= mask - 1u; // clear lowest set bit

            const bool in_tri = point_in_triangle(
                x_mm,              y_mm,
                static_cast<float>(values.R_ROI_AX[i]), static_cast<float>(values.R_ROI_AY[i]),  // vertex A
                static_cast<float>(values.R_ROI_BX[i]), static_cast<float>(values.R_ROI_BY[i]),  // vertex B
                static_cast<float>(values.R_ROI_CX[i]), static_cast<float>(values.R_ROI_CY[i])   // vertex C
            );

            if (in_tri)
                new_state |= static_cast<uint16_t>(1u << i);

            RoiRuntime &rt = s_rt[i];

            if (in_tri && !rt.inside)
            {
                // ── Enter ────────────────────────────────────────────────────
                rt.inside        = true;
                rt.dwell_accum_ms = 0.0f;
                rt.dwell_fired   = false;
                fire_event(i, RoiEventType::Enter);
            }
            else if (!in_tri && rt.inside)
            {
                // ── Exit ─────────────────────────────────────────────────────
                rt.inside        = false;
                rt.dwell_accum_ms = 0.0f;
                rt.dwell_fired   = false;
                fire_event(i, RoiEventType::Exit);
            }
            else if (in_tri && !rt.dwell_fired)
            {
                // ── Dwell accumulation ────────────────────────────────────────
                rt.dwell_accum_ms += dt_ms;
                if (rt.dwell_accum_ms >= static_cast<float>(values.R_ROI_DWELL_MS[i]))
                {
                    rt.dwell_fired = true;
                    fire_event(i, RoiEventType::Dwell);
                    ESP_LOGD(kTag, "Dwell fired roi=%u after %.1f ms",
                             static_cast<unsigned>(i),
                             static_cast<double>(rt.dwell_accum_ms));
                }
            }
        }

        values.R_ROI_STATE = new_state;
    }

    // ── Write callbacks ───────────────────────────────────────────────────────
    void write_roi_enable(msg_t &msg)
    {
        if (!check_u16_scalar(msg)) { send_write_error(msg.header.address); return; }

        const uint16_t new_mask = *reinterpret_cast<uint16_t *>(msg.payload);
        const uint16_t disabled = values.R_ROI_ENABLE & ~new_mask;

        // Cleanly close any open visits for ROIs that are being disabled
        for (uint8_t i = 0; i < kMaxRois; ++i)
        {
            if ((disabled & (1u << i)) && s_rt[i].inside)
                fire_event(i, RoiEventType::Exit);
        }

        // Reset runtime state for disabled ROIs
        uint16_t d = disabled;
        while (d)
        {
            const uint8_t i = static_cast<uint8_t>(__builtin_ctz(d));
            d &= d - 1u;
            s_rt[i] = {};
        }

        HarpCore::copy_msg_payload_to_register(msg);
        ESP_LOGI(kTag, "ROI enable mask -> 0x%04x", static_cast<unsigned>(new_mask));
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    /**
     * @brief Handles writes to any of the six vertex coordinate registers.
     *
     * The host sends a full 16-element float array (64 bytes) for the
     * addressed coordinate register (AX, AY, BX, BY, CX, or CY).
     * Partial single-triangle writes are intentionally not supported to keep
     * the register layout compact — the host library can read-modify-write
     * the 64-byte array atomically.
     */
    void write_roi_vertex(msg_t &msg)
    {
        if (!check_u16_array(msg)) { send_write_error(msg.header.address); return; }
        HarpCore::copy_msg_payload_to_register(msg);
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    void write_roi_dwell(msg_t &msg)
    {
        if (!check_u16_array(msg)) { send_write_error(msg.header.address); return; }
        HarpCore::copy_msg_payload_to_register(msg);
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    // ── Read callbacks ────────────────────────────────────────────────────────
    void read_roi_enable(uint8_t address)  { HarpCApp::read_reg_generic(address); }
    void read_roi_vertex(uint8_t address)  { HarpCApp::read_reg_generic(address); }
    void read_roi_dwell(uint8_t address)   { HarpCApp::read_reg_generic(address); }
    void read_roi_state(uint8_t address)   { HarpCApp::read_reg_generic(address); }
    void read_roi_event(uint8_t address)   { HarpCApp::read_reg_generic(address); }

} // namespace RoiAppRegs
