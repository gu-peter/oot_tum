#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify ofdm_tx produces VALID OFDM on the current image, independent of ofdm_rx.

Feeds the golden payload dibits into ofdm_tx, uses radio0's DIGITAL loopback to
capture ofdm_tx's modulated output (radio0.out_0 -> ep4 -> host), and compares it
to the golden modulated waveform ofdm_tx_expected.hex. This tells us whether the
clock change kept the TX core FUNCTIONALLY correct (not just low-underflow).
"""
import os, sys
import numpy as np
import uhd
from rfnoc_oot_tum import OfdmTxSlBlockControl

DEV = ("addr=10.157.161.243, master_clock_rate=250e6, num_recv_frames=4096, "
       "recv_frame_size=1472, recv_buff_size=50000000, num_send_frames=4096, "
       "send_frame_size=8000, send_buff_size=50000000")
RATE = 250e6
_H = os.path.dirname(os.path.abspath(__file__))
PAYLOAD = os.path.join(_H, "ofdm_tx_input.hex")
GOLDEN_WF = os.path.join(_H, "ofdm_tx_expected.hex")
NSAMP = 8960          # samples / frame
DIBITS = 4560
DPW = 16

def load_hex(p, dt=np.uint32):
    return np.loadtxt(p, dtype=dt, converters={0: lambda s:int(s,16)}).reshape(-1)

def pack(payload):
    d=(np.asarray(payload).reshape(-1)&3).astype(np.uint32)
    cols=d.reshape(-1,DPW); w=np.zeros(cols.shape[0],np.uint32)
    for p in range(DPW): w|=(cols[:,p]&3)<<(2*p)
    return ((w&0xFFFF)<<16)|((w>>16)&0xFFFF)

def main():
    g=uhd.rfnoc.RfnocGraph(DEV)
    sa=uhd.usrp.StreamArgs("sc16","sc16"); sa.args="spp=1024"
    txs=g.create_tx_streamer(1,sa)
    sar=uhd.usrp.StreamArgs("sc16","sc16"); sar.args="spp=1024"
    rxs=g.create_rx_streamer(1,sar)
    tx=OfdmTxSlBlockControl(g.get_block("0/Ofdm_tx_sl#0"))
    r0=uhd.rfnoc.RadioControl(g.get_block("0/Radio#0"))
    g.connect(txs,0,tx.get_unique_id(),0)
    uhd.rfnoc.connect_through_blocks(g,tx.get_unique_id(),0,r0.get_unique_id(),0)
    g.connect(r0.get_unique_id(),0,rxs,0)   # radio0.out_0 -> ep4 -> host
    g.commit()
    r0.set_rate(RATE)
    r0.poke32(0x1000,1)   # DIGITAL loopback: ofdm_tx output -> radio0 RX
    print("radio0 digital loopback ON")

    import threading,time
    pay=load_hex(PAYLOAD,np.uint8)&3
    one=pack(pay[:DIBITS]).astype(np.uint32)
    data=np.tile(one,32).reshape(1,-1)
    # LOOP MODE startup (mirrors transceiver_rf_live): feed 1 frame, stop, enable
    tx.set_enable(False)
    try: tx.set_loop_enable(True)
    except AttributeError: print("no loop"); return
    stop=threading.Event()
    def feed():
        m=uhd.types.TXMetadata(); first=True
        while not stop.is_set():
            m.start_of_burst=first; m.end_of_burst=False
            try: txs.send(data,m,timeout=1.0)
            except Exception: break
            first=False
        m.start_of_burst=False; m.end_of_burst=True
        try: txs.send(data[:,:0],m,timeout=1.0)
        except Exception: pass
    ft=threading.Thread(target=feed,daemon=True); ft.start()
    t=time.time()+3.0
    while time.time()<t and tx.get_tx_payload_ready(): time.sleep(0.001)
    time.sleep(0.05); stop.set(); ft.join(timeout=2.0)
    tx.set_enable(True); time.sleep(0.3)   # in-FPGA loop drives radio0 gap-free

    # capture radio0 RX (digital loopback of ofdm_tx output) via start_cont
    cap=12*NSAMP
    cmd=uhd.types.StreamCMD(uhd.types.StreamMode.start_cont); cmd.stream_now=True
    rxs.issue_stream_cmd(cmd)
    md=uhd.types.RXMetadata(); out=np.zeros((1,cap),np.uint32); got=0
    while got<cap:
        try: n=rxs.recv(out[:,got:],md,timeout=2.0)
        except Exception: break
        if n<=0 or "overflow" in str(md.error_code).lower(): break
        got+=n
    sm=getattr(uhd.types.StreamMode,"stop_cont",None)
    if sm is not None:
        try: rxs.issue_stream_cmd(uhd.types.StreamCMD(sm))
        except Exception: pass
    try: tx.set_loop_enable(False)
    except AttributeError: pass
    tx.set_enable(False); r0.poke32(0x1000,0)
    print(f"captured {got} samples")
    if got<2*NSAMP:
        print("FAIL: too few samples captured"); return

    # half-swap to item32, get magnitude; check it's structured OFDM not garbage/zeros
    w=out[0,:got]
    ws=(((w&0xFFFF)<<16)|((w>>16)&0xFFFF)).astype(np.uint32)
    I=((ws>>16)&0xFFFF).astype(np.uint16).view(np.int16).astype(np.float64)
    Q=(ws&0xFFFF).astype(np.uint16).view(np.int16).astype(np.float64)
    mag=np.abs(I+1j*Q)
    print(f"capture stats: rms={np.sqrt((mag**2).mean()):.0f} max={mag.max():.0f} "
          f"nonzero={np.count_nonzero(mag)}/{len(mag)} ({100*np.count_nonzero(mag)/len(mag):.0f}%)")

    # cross-correlate one golden frame against the capture to find a frame & score it
    gw=load_hex(GOLDEN_WF,np.uint32)
    gws=(((gw&0xFFFF)<<16)|((gw>>16)&0xFFFF)).astype(np.uint32)
    gI=((gws>>16)&0xFFFF).astype(np.uint16).view(np.int16).astype(np.float64)
    gQ=(gws&0xFFFF).astype(np.uint16).view(np.int16).astype(np.float64)
    gc=(gI+1j*gQ)[:NSAMP]; cc=(I+1j*Q)
    # normalized cross-correlation magnitude over offsets
    best=(-1,0.0)
    for off in range(0,len(cc)-NSAMP, 4):
        seg=cc[off:off+NSAMP]
        d=np.vdot(gc,seg)
        nrm=(np.linalg.norm(gc)*np.linalg.norm(seg))+1e-9
        s=abs(d)/nrm
        if s>best[1]: best=(off,s)
    print(f"best frame correlation with golden waveform: {best[1]:.3f} at offset {best[0]} "
          f"(1.0=perfect, <0.3=garbage)")
    print("VERDICT:", "TX OUTPUT VALID (matches golden)" if best[1]>0.7
          else ("TX partially correct" if best[1]>0.4 else "TX OUTPUT GARBAGE -- core broken by clock change"))

if __name__=="__main__": main()
