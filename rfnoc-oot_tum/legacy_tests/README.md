# Legacy Python diagnostics

These scripts document earlier OFDM development, including scalar and
8,960-sample cores, alternative 250/400 MHz images, direct host TX, finite
captures, burst cycling, radio-split experiments, and special debug images.

They are retained as historical material for debugging or future regression
work. They are not part of the current application and must not be treated as
the reference architecture. Several scripts contain old frame dimensions,
device topology assumptions, and asset paths that need review before reuse.

The authoritative application is `../txrx_replay_cycle.py`. Current normal
operation must use continuous Replay TX and continuous RX streaming without
bursts. Current constants and bit helpers are in `../ofdm_stream_utils.py`.

Scripts in this directory may import one another. When investigating one,
review its header and constants against the active FPGA image before running
it. Do not copy its burst or `num_done` control flow into the current streaming
application.
