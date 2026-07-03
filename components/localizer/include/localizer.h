#pragma once

#include "load_cell.h"

#include "esp_err.h"

namespace localizer
{
    struct Vec2f
    {
        float x = 0.0f;
        float y = 0.0f;
    };

    struct CoP
    {
        localizer::Vec2f position{};
        localizer::LoadCellGroupSample sample{};
        float total_weight = 0.0f;
        bool  valid = false;
    };

    enum class NoWeightPolicy
    {
        Ignore,
        HoldLast,
        Invalidate,
    };

    class Localizer
    {
    public:
        Localizer(LoadCellGroup& group,
                  size_t channel_count,
                  const Vec2f* positions,
                  float min_total_weight = 0.0f,
                  NoWeightPolicy policy = NoWeightPolicy::HoldLast);

        esp_err_t init();
        esp_err_t start();
        esp_err_t stop();

        // Compute CoP from sample
        bool compute(const LoadCellGroupSample& sample,
                     CoP& out);

        float filter(float x,
                     float alpha,
                     float& state,
                     bool& has_state);

        esp_err_t setFilterAlpha(float alpha);
        float filterAlpha() const;

        void resetFilter();

        // Pull + compute
        bool getCoP(CoP& out,
                    TickType_t timeout);

        // Tare all channels
        esp_err_t tare(uint16_t samples,
                       TickType_t timeout);

        // Calibrate with weight placed at center
        esp_err_t calibrate(float known_weight,
                            uint16_t samples,
                            TickType_t timeout);

        esp_err_t setNoWeightPolicy(NoWeightPolicy policy);
        NoWeightPolicy noWeightPolicy() const;

        esp_err_t setMinTotalWeight(float weight);
        float minTotalWeight() const;

        bool isRunning() const;

    private:
        LoadCellGroup& group_;
        size_t channel_count_;

        const Vec2f* positions_;

        float min_total_weight_;
        NoWeightPolicy policy_;

        CoP last_cop_{};

        bool filter_enabled_ = false;
        float filter_alpha_ = 1.0f;
        struct { float x = 0.0f; float y = 0.0f; } filter_state_{};
        struct { bool x = false; bool y = false; } filter_has_state_{};
    };
}
