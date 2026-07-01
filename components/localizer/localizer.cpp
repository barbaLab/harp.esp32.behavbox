#include "localizer.h"

namespace localizer
{
    Localizer::Localizer(LoadCellGroup& group,
                         size_t channel_count,
                         const Vec2f* positions,
                         float min_total_weight,
                         NoWeightPolicy policy)
        : group_(group)
        , channel_count_(channel_count)
        , positions_(positions)
        , min_total_weight_(min_total_weight)
        , policy_(policy)
    {}

    esp_err_t Localizer::init()
    {
        return group_.init();
    }

    esp_err_t Localizer::start()
    {
        return group_.start();
    }

    esp_err_t Localizer::stop()
    {
        return group_.stop();
    }

    // ------------------------------------------------------------
    // Compute CoP
    // ------------------------------------------------------------
    bool Localizer::compute(const LoadCellGroupSample& sample,
                            CoP& out)
    {
        if (!sample.valid)
            return false;

        float sum_w  = 0.0f;
        float sum_xw = 0.0f;
        float sum_yw = 0.0f;

        for (size_t i = 0; i < sample.channel_count; ++i)
        {
            if (!(sample.valid_mask & (1u << i)))
                continue;

            float w = sample.values[i];

            if (w <= 0.0f)
                continue;

            sum_w  += w;
            sum_xw += w * positions_[i].x;
            sum_yw += w * positions_[i].y;
        }

        if (last_cop_.valid)
        {
            out = last_cop_;
        }
        out.sample = sample;
        out.total_weight = sum_w;
        out.valid = false;

        // --------------------------------------------------------
        // NO WEIGHT HANDLING
        // --------------------------------------------------------
        if (sum_w < min_total_weight_)
        {
            if (policy_ == NoWeightPolicy::HoldLast && last_cop_.valid)
            { return true; }
            else if (policy_ == NoWeightPolicy::Invalidate)
            {
                out.position = {-1.0f, -1.0f};
                return true;
            }
            else
            { return false; }
        }

        // --------------------------------------------------------
        // VALID CoP
        // --------------------------------------------------------
        out.position.x = sum_xw / sum_w;
        out.position.y = sum_yw / sum_w;
        out.valid = true;

        last_cop_ = out;

        return true;
    }

    // ------------------------------------------------------------
    bool Localizer::getCoP(CoP& out,
                           TickType_t timeout)
    {
        LoadCellGroupSample sample{};

        if (!group_.getSample(sample, timeout))
            return false;

        return compute(sample, out);
    }

    // ------------------------------------------------------------
    // TARE (all channels simultaneously)
    // ------------------------------------------------------------
    esp_err_t Localizer::tare(uint16_t samples,
                              TickType_t timeout)
    {
        last_cop_.valid = false;  // reset state
        return group_.tare(samples, timeout);
    }

    // ------------------------------------------------------------
    // CALIBRATION (center)
    // ------------------------------------------------------------
    esp_err_t Localizer::calibrate(float known_weight,
                                   uint16_t samples,
                                   TickType_t timeout)
    {
        if (known_weight <= 0.0f || channel_count_ == 0)
            return ESP_ERR_INVALID_ARG;

        float per_channel = known_weight / static_cast<float>(channel_count_);

        last_cop_.valid = false;

        return group_.calibrate(per_channel, samples, timeout);
    }
}