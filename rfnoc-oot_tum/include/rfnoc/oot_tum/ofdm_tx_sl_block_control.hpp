//
// Copyright 2026 <author>
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

#pragma once

#include <rfnoc/oot_tum/config.hpp>
#include <uhd/rfnoc/noc_block_base.hpp>
#include <cstdint>

namespace rfnoc { namespace oot_tum {

/*! Block controller: Describe me!
 */
class RFNOC_OOT_TUM_API ofdm_tx_sl_block_control : public uhd::rfnoc::noc_block_base
{
public:
    RFNOC_DECLARE_BLOCK(ofdm_tx_sl_block_control)

    // List all registers here if you need to know their address in the block controller:
    //! The register address of the txPayloadReady status flag
    static const uint32_t REG_TX_PAYLOAD_READY;
    //! The register address of the enable control flag
    static const uint32_t REG_ENABLE;
    //! The register address of the in-FPGA payload-loop (replay) control flag
    static const uint32_t REG_LOOP_ENABLE;
    //! The register address of the payload-loop captured status flag
    static const uint32_t REG_LOOP_CAPTURED;

    /*! Returns whether the txPayload input is ready to accept more data.
     *
     * This tells the host when new input samples may be flushed into the
     * block.
     */
    virtual bool get_tx_payload_ready() = 0;

    /*! Enable or disable the OFDM transmitter
     */
    virtual void set_enable(const bool enable) = 0;

    /*! Returns whether the OFDM transmitter is currently enabled
     */
    virtual bool get_enable() = 0;

    /*! Enable or disable in-FPGA payload loop (replay) mode.
     *
     * When enabled, the block captures one frame of payload from the host and
     * then replays it cyclically to the OFDM core forever, so the host need not
     * keep feeding. This yields a gap-free continuous (periodic) waveform and
     * keeps the one-shot receiver locked indefinitely. Set this before enabling
     * the transmitter and feed at least one frame of payload.
     */
    virtual void set_loop_enable(const bool enable) = 0;

    /*! Returns whether payload-loop (replay) mode is currently enabled
     */
    virtual bool get_loop_enable() = 0;

    /*! Returns whether payload-loop mode has captured one complete frame. */
    virtual bool get_loop_captured() = 0;
};

}} // namespace rfnoc::oot_tum
