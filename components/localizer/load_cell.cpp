#include "load_cell.h"

#include <math.h>

namespace localizer
{
    // ============================================================
    // Base
    // ============================================================

    namespace detail
    {
        float LoadCellBase::convert(float raw,
                                    float offset,
                                    float scale)
        {
            return (raw - offset) * scale;
        }

        float LoadCellBase::filter(float x,
                                   float alpha,
                                   float& state,
                                   bool& has_state)
        {
            if (!has_state)
            {
                state = x;
                has_state = true;
                return x;
            }

            state = alpha * x + (1.0f - alpha) * state;
            return state;
        }

        void LoadCellBase::resetFilter(float& state,
                                       bool& has_state)
        {
            state = 0.0f;
            has_state = false;
        }

        bool LoadCellBase::isValidAlpha(float alpha)
        {
            return (alpha > 0.0f && alpha <= 1.0f && isfinite(alpha));
        }
    }

    // ============================================================
    // LoadCell (single)
    // ============================================================

    LoadCell::LoadCell(IGenericADC& adc,
                       float scale,
                       float offset)
        : adc_(adc)
        , scale_(scale)
        , offset_(offset)
    {
        if (!isfinite(scale_) || scale_ == 0.0f)
        {
            scale_ = 1.0f;
        }
    }

    esp_err_t LoadCell::init()  { return adc_.init(); }
    esp_err_t LoadCell::start() { filter_has_state_ = false; return adc_.start(); }
    esp_err_t LoadCell::stop()  { return adc_.stop(); }

    bool LoadCell::isRunning() const
    {
        return adc_.isRunning();
    }

    bool LoadCell::getSample(LoadCellSample& out,
                            TickType_t timeout)
    {
        AdcRawSample raw{};

        if (!adc_.getSample(raw, timeout) || !raw.valid)
            return false;

        float value = detail::LoadCellBase::convert(
            raw.raw,
            offset_,
            scale_);

        bool filtered = false;

        if (filter_enabled_)
        {
            value = detail::LoadCellBase::filter(
                value,
                iir_alpha_,
                filter_state_,
                filter_has_state_);

            filtered = true;
        }

        out = {
            raw.t_us,
            raw.raw,
            raw.sequence,
            raw.valid,
            value,
            filtered
        };

        latest_sample_ = out;
        return true;
    }

    bool LoadCell::getLatestSample(LoadCellSample&) const
    {
        return false;
    }

    // ---------- tare (single) ----------

    esp_err_t LoadCell::tare(uint16_t samples,
                             TickType_t timeout)
    {
        if (samples == 0) return ESP_ERR_INVALID_ARG;

        double acc = 0;
        uint16_t count = 0;

        for (uint16_t i = 0; i < samples; ++i)
        {
            AdcRawSample s{};
            if (!adc_.getSample(s, timeout) || !s.valid)
                return ESP_ERR_TIMEOUT;

            acc += s.raw;
            count++;
        }

        offset_ = acc / count;
        filter_has_state_ = false;

        return ESP_OK;
    }

    // ---------- calibrate (single) ----------

    esp_err_t LoadCell::calibrate(float known_weight,
                                 uint16_t samples,
                                 TickType_t timeout)
    {
        if (known_weight == 0) return ESP_ERR_INVALID_ARG;

        double acc = 0;
        uint16_t count = 0;

        for (uint16_t i = 0; i < samples; ++i)
        {
            AdcRawSample s{};
            if (!adc_.getSample(s, timeout) || !s.valid)
                return ESP_ERR_TIMEOUT;

            acc += s.raw;
            count++;
        }

        float avg = acc / count;
        float denom = avg - offset_;

        if (denom == 0.0f)
            return ESP_ERR_INVALID_STATE;

        scale_ = known_weight / denom;
        filter_has_state_ = false;

        return ESP_OK;
    }

    esp_err_t LoadCell::setScale(float s)
    {
        if (!isfinite(s) || s == 0)
            return ESP_ERR_INVALID_ARG;

        scale_ = s;
        return ESP_OK;
    }

    void LoadCell::setOffset(float o)
    {
        offset_ = o;
        filter_has_state_ = false;
    }

    // ---------- filter (single) ----------
    esp_err_t LoadCell::enableFilter(bool enable)
    {
        filter_enabled_ = enable;

        if (!enable)
        {
            detail::LoadCellBase::resetFilter(
                filter_state_,
                filter_has_state_);
        }

        return ESP_OK;
    }

    bool LoadCell::isFilterEnabled() const
    {
        return filter_enabled_;
    }

    esp_err_t LoadCell::setIirAlpha(float alpha)
    {
        if (!detail::LoadCellBase::isValidAlpha(alpha))
            return ESP_ERR_INVALID_ARG;

        iir_alpha_ = alpha;

        detail::LoadCellBase::resetFilter(
            filter_state_,
            filter_has_state_);

        return ESP_OK;
    }

    float LoadCell::iirAlpha() const
    {
        return iir_alpha_;
    }

    void LoadCell::resetFilter()
    {
        detail::LoadCellBase::resetFilter(
            filter_state_,
            filter_has_state_);
    }

    // ============================================================
    // LoadCellGroup
    // ============================================================

    LoadCellGroup::LoadCellGroup(HX711Group& adc,
                                 size_t channel_count)
        : adc_(adc)
        , channel_count_(channel_count)
    {
        for (size_t i = 0; i < channel_count_; ++i)
        {
            scale_[i]  = 1.0f;
            offset_[i] = 0.0f;
            filter_has_state_[i] = false;
        }
    }

    esp_err_t LoadCellGroup::init()  { return adc_.init(); }
    esp_err_t LoadCellGroup::start() { return adc_.start(); }
    esp_err_t LoadCellGroup::stop()  { return adc_.stop(); }

    bool LoadCellGroup::isRunning() const
    {
        return adc_.isRunning();
    }

    bool LoadCellGroup::getSample(LoadCellGroupSample& out,
                                  TickType_t timeout)
    {
        AdcRawGroupSample raw{};

        if (!adc_.getSample(raw, timeout) || !raw.valid)
            return false;

        out.t_us          = raw.t_us;
        out.sequence      = raw.sequence;
        out.channel_count = raw.channel_count;
        out.valid_mask    = raw.valid_mask;
        out.valid         = raw.valid;

        for (size_t i = 0; i < raw.channel_count; ++i)
        {
            float v = detail::LoadCellBase::convert(
                raw.raw[i],
                offset_[i],
                scale_[i]);

            if (filter_enabled_)
            {
                v = detail::LoadCellBase::filter(
                    v,
                    iir_alpha_,
                    filter_state_[i],
                    filter_has_state_[i]);

                out.filtered = true;
            }

            out.raw[i]    = raw.raw[i];
            out.values[i] = v;
        }

        return true;
    }

    // ---------- tare (group) ----------

    esp_err_t LoadCellGroup::tare(size_t channel,
                                         uint16_t samples,
                                         TickType_t timeout)
    {
        if (channel >= channel_count_ || samples == 0)
            return ESP_ERR_INVALID_ARG;

        double acc = 0;
        uint16_t count = 0;

        for (uint16_t i = 0; i < samples; ++i)
        {
            AdcRawGroupSample s{};
            if (!adc_.getSample(s, timeout) || !s.valid)
                return ESP_ERR_TIMEOUT;

            if (channel >= s.channel_count)
                return ESP_ERR_INVALID_STATE;

            acc += s.raw[channel];
            count++;
        }

        offset_[channel] = acc / count;
        filter_has_state_[channel] = false;

        return ESP_OK;
    }

    esp_err_t LoadCellGroup::tare(uint16_t samples,
                                  TickType_t timeout)
    { 
        for (size_t channel = 0; channel < channel_count_; ++channel)
        {
            esp_err_t err = tare(channel, samples, timeout);
            if (err != ESP_OK)
                return err;
        }
        return ESP_OK;
    }

    // ---------- calibrate (group) ----------

    esp_err_t LoadCellGroup::calibrate(size_t channel,
                                              float known_weight,
                                              uint16_t samples,
                                              TickType_t timeout)
    {
        if (channel >= channel_count_ || known_weight == 0 || samples == 0)
            return ESP_ERR_INVALID_ARG;

        double acc = 0;
        uint16_t count = 0;

        for (uint16_t i = 0; i < samples; ++i)
        {
            AdcRawGroupSample s{};
            if (!adc_.getSample(s, timeout) || !s.valid)
                return ESP_ERR_TIMEOUT;

            acc += s.raw[channel];
            count++;
        }

        float avg = acc / count;
        float denom = avg - offset_[channel];

        if (denom == 0.0f)
            return ESP_ERR_INVALID_STATE;

        scale_[channel] = known_weight / denom;
        filter_has_state_[channel] = false;

        return ESP_OK;
    }

    esp_err_t LoadCellGroup::calibrate(float known_weight,
                                       uint16_t samples,
                                       TickType_t timeout)
    {
        for (size_t channel = 0; channel < channel_count_; ++channel)
        {
            esp_err_t err = calibrate(channel, known_weight, samples, timeout);
            if (err != ESP_OK)
                return err;
        }
        return ESP_OK;
    }

    esp_err_t LoadCellGroup::setScale(size_t channel, float scale)
    {
        if (channel >= channel_count_) return ESP_ERR_INVALID_ARG;
        if (!isfinite(scale) || scale == 0) return ESP_ERR_INVALID_ARG;

        scale_[channel] = scale;
        return ESP_OK;
    }

    esp_err_t LoadCellGroup::setOffset(size_t channel, float offset)
    {
        if (channel >= channel_count_) return ESP_ERR_INVALID_ARG;

        offset_[channel] = offset;
        filter_has_state_[channel] = false;

        return ESP_OK;
    }

    // ---------- filter (group) ----------

    esp_err_t LoadCellGroup::enableFilter(bool enable)
    {
        filter_enabled_ = enable;

        if (!enable)
        {
            for (size_t i = 0; i < channel_count_; ++i)
            {
                detail::LoadCellBase::resetFilter(
                    filter_state_[i],
                    filter_has_state_[i]);
            }
        }

        return ESP_OK;
    }

    bool LoadCellGroup::isFilterEnabled() const
    {
        return filter_enabled_;
    }

    esp_err_t LoadCellGroup::setIirAlpha(float alpha)
    {
        if (!detail::LoadCellBase::isValidAlpha(alpha))
            return ESP_ERR_INVALID_ARG;

        iir_alpha_ = alpha;

        for (size_t i = 0; i < channel_count_; ++i)
        {
            detail::LoadCellBase::resetFilter(
                filter_state_[i],
                filter_has_state_[i]);
        }

        return ESP_OK;
    }

    float LoadCellGroup::iirAlpha() const
    {
        return iir_alpha_;
    }

    void LoadCellGroup::resetFilter()
    {
        for (size_t i = 0; i < channel_count_; ++i)
        {
            detail::LoadCellBase::resetFilter(
                filter_state_[i],
                filter_has_state_[i]);
        }
    }
}
