#include "load_cell.h"

#include <math.h>
#include <algorithm>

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
                                   float* buffer,
                                   size_t& buffer_count)
        {
            size_t buffer_length = detail::LoadCellBase::kFilterLength;
            size_t index = buffer_count % buffer_length;
            buffer[index] = x;
            buffer_count++;

            size_t count = (buffer_count < buffer_length) ? buffer_count : buffer_length;

            float sorted[buffer_length];
            for (size_t i = 0; i < count; ++i)
            {
                sorted[i] = buffer[i];
            }

            std::sort(sorted, sorted + count);

            return sorted[count / 2];
        }

        void LoadCellBase::resetFilter(size_t& buffer_count)
        {
            buffer_count = 0;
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
    esp_err_t LoadCell::start() { resetFilter(); return adc_.start(); }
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
                filter_buffer_,
                filter_buffer_count_);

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

        return true;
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
        resetFilter();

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
        resetFilter();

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
        resetFilter();
    }

    // ---------- filter (single) ----------
    esp_err_t LoadCell::enableFilter(bool enable)
    {
        filter_enabled_ = enable;

        if (!enable)
        {
            resetFilter();
        }

        return ESP_OK;
    }

    bool LoadCell::isFilterEnabled() const
    {
        return filter_enabled_;
    }

    void LoadCell::resetFilter()
    {
        detail::LoadCellBase::resetFilter(filter_buffer_count_);
    }

    // ============================================================
    // LoadCellGroup
    // ============================================================

    LoadCellGroup::LoadCellGroup(IGenericADCGroup& adc,
                                 size_t channel_count)
        : adc_(adc)
        , channel_count_(channel_count)
    {
        for (size_t i = 0; i < channel_count_; ++i)
        {
            scale_[i]  = 1.0f;
            offset_[i] = 0.0f;
            resetFilter(i);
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
                    filter_buffer_[i],
                    filter_buffer_count_[i]);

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
        resetFilter(channel);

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
        resetFilter(channel);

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
        resetFilter(channel);

        return ESP_OK;
    }

    // ---------- filter (group) ----------

    esp_err_t LoadCellGroup::enableFilter(bool enable)
    {
        filter_enabled_ = enable;

        if (!enable)
        {
            resetFilter();
        }

        return ESP_OK;
    }

    bool LoadCellGroup::isFilterEnabled() const
    {
        return filter_enabled_;
    }

    void LoadCellGroup::resetFilter(size_t channel)
    {
        if (channel >= channel_count_) return;

        detail::LoadCellBase::resetFilter(
            filter_buffer_count_[channel]);
    }

    void LoadCellGroup::resetFilter()
    {
        for (size_t i = 0; i < channel_count_; ++i)
        {
            resetFilter(i);
        }
    }
}
