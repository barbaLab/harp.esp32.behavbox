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
    {
        resetFilter();
    }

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
        resetFilter();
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

        out.position.x = filter(sum_xw / sum_w, filter_alpha_, filter_state_.x, filter_has_state_.x);
        out.position.y = filter(sum_yw / sum_w, filter_alpha_, filter_state_.y, filter_has_state_.y);
        out.position.x = sum_xw / sum_w;
        out.position.y = sum_yw / sum_w;
        out.valid = true;

        last_cop_ = out;

        return true;
    }

    float Localizer::filter(float x,
                            float alpha,
                            float& state,
                            bool& has_state)
    {
        if (!has_state)
        {
            state = x;
            has_state = true;
            return state;
        }

        state = alpha * x + (1.0f - alpha) * state;
        return state;
    }

    esp_err_t Localizer::setFilterAlpha(float alpha)
    {
        if (alpha < 0.0f || alpha > 1.0f)
            return ESP_ERR_INVALID_ARG;

        filter_alpha_ = alpha;
        resetFilter();
        return ESP_OK;
    }

    float Localizer::filterAlpha() const
    {
        return filter_alpha_;
    }

    void Localizer::resetFilter()
    {
        filter_state_ = {0.0f, 0.0f};
        filter_has_state_ = {false, false};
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

    esp_err_t Localizer::setNoWeightPolicy(NoWeightPolicy policy)
    {
        policy_ = policy;
        return ESP_OK;
    }

    NoWeightPolicy Localizer::noWeightPolicy() const
    {
        return policy_;
    }

    esp_err_t Localizer::setMinTotalWeight(float weight)
    {
        if (weight < 0.0f)
            return ESP_ERR_INVALID_ARG;

        min_total_weight_ = weight;
        return ESP_OK;
    }

    float Localizer::minTotalWeight() const
    {
        return min_total_weight_;
    }

    bool Localizer::isRunning() const
    {
        return group_.isRunning();
    }
}