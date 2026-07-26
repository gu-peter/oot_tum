//
// Copyright 2026 <author>
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

// Include our own header:
#include <rfnoc/oot_tum/ofdm_tx_sl_block_control.hpp>

// These two includes are the minimum required to implement a block:
#include <uhd/rfnoc/defaults.hpp>
#include <uhd/rfnoc/registry.hpp>

using namespace rfnoc::oot_tum;
using namespace uhd::rfnoc;

// Define register addresses here:
const uint32_t ofdm_tx_sl_block_control::REG_TX_PAYLOAD_READY = 0x00;
const uint32_t ofdm_tx_sl_block_control::REG_ENABLE           = 0x01;
const uint32_t ofdm_tx_sl_block_control::REG_LOOP_ENABLE      = 0x02;
const uint32_t ofdm_tx_sl_block_control::REG_LOOP_CAPTURED    = 0x03;

class ofdm_tx_sl_block_control_impl : public ofdm_tx_sl_block_control
{
public:
    RFNOC_BLOCK_CONSTRUCTOR(ofdm_tx_sl_block_control) {}

    bool get_tx_payload_ready() override
    {
        return static_cast<bool>(regs().peek32(REG_TX_PAYLOAD_READY) & 0x1);
    }

    void set_enable(const bool enable) override
    {
        regs().poke32(REG_ENABLE, enable ? 0x1 : 0x0);
    }

    bool get_enable() override
    {
        return static_cast<bool>(regs().peek32(REG_ENABLE) & 0x1);
    }

    void set_loop_enable(const bool enable) override
    {
        regs().poke32(REG_LOOP_ENABLE, enable ? 0x1 : 0x0);
    }

    bool get_loop_enable() override
    {
        return static_cast<bool>(regs().peek32(REG_LOOP_ENABLE) & 0x1);
    }

    bool get_loop_captured() override
    {
        return static_cast<bool>(regs().peek32(REG_LOOP_CAPTURED) & 0x1);
    }

private:
};

UHD_RFNOC_BLOCK_REGISTER_DIRECT(
    ofdm_tx_sl_block_control, 4280587519, "Ofdm_tx_sl", CLOCK_KEY_GRAPH, "bus_clk");
