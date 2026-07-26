//
// Copyright 2026 <author>
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

// Include our own header:
#include <rfnoc/oot_tum/ofdm_rx_sl_block_control.hpp>

// These two includes are the minimum required to implement a block:
#include <uhd/rfnoc/defaults.hpp>
#include <uhd/rfnoc/registry.hpp>

using namespace rfnoc::oot_tum;
using namespace uhd::rfnoc;

// Define register addresses here (must match rfnoc_block_ofdm_rx_sl.sv):
const uint32_t ofdm_rx_sl_block_control::REG_START            = 0x00;
const uint32_t ofdm_rx_sl_block_control::REG_FREQ_CORR_EN     = 0x04;
const uint32_t ofdm_rx_sl_block_control::REG_PEAK_CORRELATION = 0x08;
const uint32_t ofdm_rx_sl_block_control::REG_PEAK_THRESHOLD   = 0x0C;
const uint32_t ofdm_rx_sl_block_control::REG_PEAK_TOFFSET     = 0x10;
const uint32_t ofdm_rx_sl_block_control::REG_PEAK_FOFFSET     = 0x14;
const uint32_t ofdm_rx_sl_block_control::REG_PEAK_COUNT       = 0x18;

class ofdm_rx_sl_block_control_impl : public ofdm_rx_sl_block_control
{
public:
    RFNOC_BLOCK_CONSTRUCTOR(ofdm_rx_sl_block_control) {}

    void set_start(const bool start) override
    {
        regs().poke32(REG_START, start ? 0x1 : 0x0);
    }

    bool get_start() override
    {
        return static_cast<bool>(regs().peek32(REG_START) & 0x1);
    }

    void set_freq_correction_en(const bool enable) override
    {
        regs().poke32(REG_FREQ_CORR_EN, enable ? 0x1 : 0x0);
    }

    bool get_freq_correction_en() override
    {
        return static_cast<bool>(regs().peek32(REG_FREQ_CORR_EN) & 0x1);
    }

    uint32_t get_peak_correlation() override
    {
        return regs().peek32(REG_PEAK_CORRELATION);
    }

    uint32_t get_peak_threshold() override
    {
        return regs().peek32(REG_PEAK_THRESHOLD);
    }

    uint32_t get_peak_toffset() override
    {
        return regs().peek32(REG_PEAK_TOFFSET) & 0x3FFF;
    }

    int32_t get_peak_foffset() override
    {
        return static_cast<int32_t>(regs().peek32(REG_PEAK_FOFFSET));
    }

    uint32_t get_peak_count() override
    {
        return regs().peek32(REG_PEAK_COUNT);
    }

private:
};

UHD_RFNOC_BLOCK_REGISTER_DIRECT(
    ofdm_rx_sl_block_control, 598423896, "Ofdm_rx_sl", CLOCK_KEY_GRAPH, "bus_clk");
