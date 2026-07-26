"""TMYTEK mmWave frontend control: UDBox up/down converter + BBox beamformer.

Driven by the ``mmwave:`` section of ofdm_config.yaml. Every module listed
under ``mmwave.devices`` is activated; the ``type`` field selects the
bring-up path:

  UDBox  -- enable the configured channels, program the LO/RF/IF/BW frequency
            plan (kHz) and verify PLO lock. The IF must equal the USRP
            carrier (rf.freq).
  BBox   -- set RF mode + operating frequency (loads the calibration table
            from <working_root>/files/), select the AAKit antenna table and
            steer the initial beam. With fbs.enable the beam book is
            programmed and the module is switched to Fast Beam Steering
            (FBS) mode, after which beam switching follows the external
            TTL/beam-index pins instead of software commands.

Requires the TLKCore library >= v2.3.0 (``pip install tlkcore``); the import
happens lazily so the OFDM scripts keep working without it as long as
mmwave.enable is false. API usage follows
~/git/tlkcore-examples/examples/Python/main.py.
"""

import logging
import os

logger = logging.getLogger("mmwave")


class MmwaveError(RuntimeError):
    """A mmWave frontend could not be brought into the configured state."""


class MmwaveFrontends:
    """Owns one TLKCoreService session and every activated mmWave module."""

    def __init__(self, cfg, config_dir, radio_freq_hz=None):
        try:
            from tlkcore import (
                TLKCoreService,
                DevInterface,
                RetCode,
                RFMode,
                UDState,
                BeamType,
            )
        except ImportError as ex:
            raise MmwaveError(
                "mmwave.enable is true but the tlkcore library is not "
                "importable -- pip install 'tlkcore>=2.3.0'") from ex
        self._DevInterface = DevInterface
        self._RetCode = RetCode
        self._RFMode = RFMode
        self._UDState = UDState
        self._BeamType = BeamType

        self.cfg = cfg
        self.radio_freq_hz = radio_freq_hz
        self.root = os.path.abspath(
            os.path.join(config_dir, str(cfg.get("working_root", "."))))
        self.service = TLKCoreService(working_root=self.root)
        if not self.service.running:
            raise MmwaveError("TLKCoreService failed to start")
        logger.info("TLKCoreService v%s (working root %s)",
                    self.service.version, self.root)
        self.active = []   # SNs successfully initialized, in bring-up order

    def _call(self, func_name, *args, **kwargs):
        """Call a TLKCoreService function and unwrap/check its RetType."""
        ret = getattr(self.service, func_name)(*args, **kwargs)
        if not hasattr(ret, "RetCode"):
            return ret
        if ret.RetCode is not self._RetCode.OK:
            raise MmwaveError("%s() failed: [%s] %s"
                              % (func_name, ret.RetCode, ret.RetMsg))
        return ret.RetData

    # ---------------- connection ----------------

    def connect_all(self):
        """Scan the LAN, then init + configure every module in mmwave.devices."""
        wanted = self.cfg.get("devices") or []
        if not wanted:
            raise MmwaveError("mmwave.enable is true but mmwave.devices is empty")

        self.service.scanDevices(interface=self._DevInterface.LAN)
        scan = self.service.getScanInfo().RetData
        if not isinstance(scan, dict):
            scan = {}
        for sn, (addr, devtype, in_dfu) in scan.items():
            logger.info("Scan found: %s at %s (dev_type %d%s)", sn, addr,
                        devtype, ", in DFU" if in_dfu else "")

        for dev in wanted:
            ip, sn = dev["ip"], dev["sn"]
            hit = next((s for s, (addr, _, _) in scan.items()
                        if addr == ip or s == sn), None)
            if hit is not None:
                sn = hit
                ret = self.service.initDev(sn)
            elif dev.get("dev_type") is not None:
                # Broadcast scan cannot cross subnets; fall back to direct
                # connect with the dev_type integer recorded in the yaml.
                ret = self.service.initDev(sn=sn, address=ip,
                                           dev_type=int(dev["dev_type"]))
            else:
                raise MmwaveError(
                    f"{dev.get('type', '?')} {sn} at {ip} was not found by the "
                    f"LAN scan and no mmwave dev_type is set for direct connect")
            if ret.RetCode is not self._RetCode.OK:
                raise MmwaveError(f"initDev({sn}) failed: [{ret.RetCode}] "
                                  f"{ret.RetMsg}")
            self.active.append(sn)

            name = self.service.getDevTypeName(sn)
            logger.info("Connected %s at %s: %s, FW %s", name, ip,
                        self._call("querySN", sn),
                        self._call("queryFWVer", sn))
            cfg_type = str(dev.get("type", "")).lower()
            if "ud" in name.lower():
                kind = "UDBox"
                self._setup_udbox(sn)
            elif "bbox" in name.lower():
                kind = "BBox"
                self._setup_bbox(sn)
            else:
                raise MmwaveError(f"{sn}: unsupported device type '{name}' "
                                  f"(expected a UDBox or BBox)")
            if cfg_type and cfg_type != kind.lower():
                logger.warning("%s: yaml says type %s but the device reports "
                               "%s", sn, dev["type"], name)

    # ---------------- UDBox (up/down converter) ----------------

    def _setup_udbox(self, sn):
        ud = self.cfg.get("udbox") or {}
        for ch in ud.get("channels", [1]):
            state = getattr(self._UDState, f"CH{int(ch)}")
            self._call("setUDState", sn, 1, state)
            logger.info("%s: CH%d enabled", sn, int(ch))

        # RF is the over-the-air carrier (required). IF defaults to the radio
        # carrier (rf.freq, Hz -> kHz) and LO is derived as RF - IF, so the
        # plan stays consistent when rf.freq changes; either may still be
        # pinned explicitly under udbox: in the yaml.
        rf, bw = float(ud["rf"]), float(ud["bw"])
        if "if" in ud:
            if_ = float(ud["if"])
        elif self.radio_freq_hz is not None:
            if_ = self.radio_freq_hz / 1e3
        else:
            raise MmwaveError(
                f"{sn}: udbox.if not set and no radio carrier (rf.freq) "
                f"was passed to derive it from")
        lo = float(ud["lo"]) if "lo" in ud else rf - if_
        harmonic = self._call("getHarmonic", sn, lo, if_, bw)
        if harmonic:
            logger.warning("%s: harmonic check flags LO=%g/IF=%g/BW=%g kHz",
                           sn, lo, if_, bw)
        self._call("setUDFreq", sn, lo, rf, if_, bw)
        logger.info("%s: freq plan %s", sn, self._call("getUDFreq", sn))

        lock = self._call("getUDState", sn, self._UDState.PLO_LOCK)
        logger.info("%s: PLO lock: %r", sn, lock)
        if lock in (0, "0", False):
            raise MmwaveError(f"{sn}: PLO did not lock after setUDFreq "
                              f"(LO {lo} kHz)")

    # ---------------- BBox (beamformer antenna) ----------------

    def _setup_bbox(self, sn):
        bb = self.cfg.get("bbox") or {}
        mode = getattr(self._RFMode, str(bb.get("rf_mode", "TX")).upper())
        self._call("setRFMode", sn, mode)

        # Everything past the RF mode needs the per-unit calibration table
        # ({SN}_{freq}GHz.csv from TMYTEK). Without it the BBox still passes
        # RF at its power-on gain/phase, so treat calibration as optional
        # unless FBS was requested: warn, skip beam steering, keep the link.
        target_freq = float(bb.get("freq", 28.0))
        fbs = bb.get("fbs") or {}
        try:
            freq_list = self._call("getFrequencyList", sn)
            if not freq_list:
                raise MmwaveError(f"{sn}: no calibration table in "
                                  f"{self.root}/files/")
            if target_freq not in freq_list:
                raise MmwaveError(f"{sn}: freq {target_freq} GHz has no "
                                  f"calibration table (available: {freq_list})")
            self._call("setOperatingFreq", sn, target_freq)
        except MmwaveError as ex:
            if fbs.get("enable"):
                raise MmwaveError(
                    f"{sn}: FBS requires a valid calibration table: {ex}"
                ) from ex
            logger.warning("%s: %s -- running UNCALIBRATED: RF mode %s is "
                           "set and the RF path passes signal, but beam "
                           "steering and gain control stay unavailable", sn,
                           ex, mode.name)
            return
        gain_max = self._call("getDR", sn, mode)[1]
        logger.info("%s: %s at %.1f GHz, cali %s, max gain %.1f dB", sn,
                    mode.name, target_freq,
                    self._call("queryCaliTableVer", sn), gain_max)

        aakit_sub = str(bb.get("aakit", "4x4"))
        aakit_selected = False
        for aakit in self._call("getAAKitList", sn) or []:
            if aakit_sub in aakit:
                self._call("selectAAKit", sn, aakit)
                aakit_selected = True
                logger.info("%s: AAKit %s selected", sn, aakit)
                break
        if not aakit_selected:
            logger.warning("%s: no AAKit matching '%s' in %s/files/ -> PhiA "
                           "mode, beam steering unavailable", sn, aakit_sub,
                           self.root)

        beam = bb.get("beam") or {}
        if aakit_selected:
            db = gain_max if beam.get("db") is None else float(beam["db"])
            theta = float(beam.get("theta", 0))
            phi = float(beam.get("phi", 0))
            self._call("setBeamAngle", sn, db, theta, phi)
            logger.info("%s: initial beam %.1f dB, theta %g, phi %g", sn, db,
                        theta, phi)

        fbs = bb.get("fbs") or {}
        if fbs.get("enable"):
            self._setup_fbs(sn, fbs, mode, gain_max, aakit_selected)

    def _setup_fbs(self, sn, fbs, mode, gain_max, aakit_selected):
        """Program the beam book and switch the BBox to Fast Beam Steering."""
        csv = fbs.get("csv")
        if csv:
            from tlkcore import TMYBeamConfig
            batch = TMYBeamConfig(sn, self.service,
                                  os.path.join(self.root, csv))
            if not batch.applyBeams():
                raise MmwaveError(f"{sn}: FBS batch import of {csv} failed")
            logger.info("%s: FBS beam book imported from %s", sn, csv)
        else:
            if not aakit_selected:
                raise MmwaveError(f"{sn}: FBS beam patterns need a selected "
                                  f"AAKit (PhiA mode cannot steer)")
            id_limit = self._call("getBeamIdStorage", sn)
            for b in fbs.get("beams") or []:
                config = {
                    "db": gain_max if b.get("db") is None else float(b["db"]),
                    "theta": float(b.get("theta", 0)),
                    "phi": float(b.get("phi", 0)),
                }
                self._call("setBeamPattern", sn, mode, int(b["id"]),
                           self._BeamType.BEAM, config)
                logger.info("%s: FBS beam %d/%s: %s", sn, int(b["id"]),
                            id_limit, config)
        self._call("setFastParallelMode", sn, True)
        logger.info("%s: FBS mode ON -- beam switching now follows the "
                    "external beam-index/TTL pins", sn)

    # ---------------- teardown ----------------

    def shutdown(self):
        """Release every initialized module; settings persist in hardware."""
        while self.active:
            sn = self.active.pop()
            try:
                self.service.DeInitDev(sn)
            except Exception as ex:
                logger.warning("DeInitDev(%s) failed: %s", sn, ex)


def connect_mmwave_frontends(cfg, config_dir, radio_freq_hz=None):
    """Activate all configured mmWave modules; no-op when disabled.

    ``radio_freq_hz`` is the X440 carrier (rf.freq); when set, the UDBox IF
    defaults to it and the LO to RF - IF unless pinned in the yaml.

    Returns an MmwaveFrontends handle (call .shutdown() when done) or None
    when cfg is missing or mmwave.enable is false.
    """
    if not cfg or not cfg.get("enable", False):
        return None
    if not logging.getLogger().handlers:
        logging.basicConfig(
            level=logging.INFO,
            format="%(asctime)s - %(name)s [%(levelname)s] %(message)s")
    frontends = MmwaveFrontends(cfg, config_dir, radio_freq_hz)
    try:
        frontends.connect_all()
    except Exception:
        frontends.shutdown()
        raise
    return frontends
