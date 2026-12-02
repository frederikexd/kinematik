"""Characterization suite for suspension/daq_plan.py (mutation gate); see tests/_golden.py. The 14-channel sample
plan with a fault planted for every check, every catalog sensor alone and with its questions knocked out one at a
time, the CAN frame arithmetic for every DLC, bus loads at three bitrates, the coolant delta-T budget, power and
storage budgets, the BMS bridge (refused, fitting, overrun) and the plan's verdict, markdown and CSV."""
import dataclasses

from suspension import daq_plan as D
from suspension import daq_sample as S
from tests._golden_lazy import check_lazy
from tests._golden import plain as _plain


def plain(x):
    """tests._golden.plain, with sets sorted (their repr follows the hash seed)."""
    if dataclasses.is_dataclass(x) and not isinstance(x, type):
        return {f.name: plain(getattr(x, f.name)) for f in dataclasses.fields(x)}
    if isinstance(x, (set, frozenset)):
        return sorted((plain(v) for v in x), key=repr)
    if isinstance(x, dict):
        return {str(k): plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    return _plain(x)


def _try(fn, *a, **kw):
    try:
        return plain(fn(*a, **kw))
    except (ValueError, KeyError, TypeError) as e:
        return {"raised": type(e).__name__, "message": str(e)}


def _sensor(s):
    return {"na": plain(s.not_applicable()), "ans": s.answered(), "done": s.completeness(), "un": s.unanswered(),
            "teams": s.affected_subteams(), "ts": s.on_tractive_system(), "span": s.span_eu(), "dict": plain(s.as_dict()),
            "chain": plain(D.signal_chain_findings(s)), "doc": plain(D.documentation_findings(s)),
            "integ": plain(D.integration_findings(s)), "can": plain(D.sensor_to_can(s, 0x123)),
            "can_ext": plain(D.sensor_to_can(s, 0x1ABCDE, extended=True))}


def _variants(s):
    """The sensor with each answered question removed, one at a time, plus a few deliberately wrong numbers."""
    out = {}
    for f in dataclasses.fields(s):
        if f.name in ("key", "name", "owner", "source", "notes", "is_estimate"):
            continue
        if getattr(s, f.name) is not None:
            out[f"no_{f.name}"] = dataclasses.replace(s, **{f.name: None})
    out["aliased"] = dataclasses.replace(s, sample_rate_hz=3.0, signal_bandwidth_hz=10.0, antialias_cutoff_hz=None)
    out["oversampled"] = dataclasses.replace(s, sample_rate_hz=5000.0, signal_bandwidth_hz=2.0, antialias_cutoff_hz=1.0)
    out["coarse"] = dataclasses.replace(s, adc_bits=6, range_min_eu=0.0, range_max_eu=1000.0, resolution_needed_eu=0.1)
    out["on_ts"] = dataclasses.replace(s, location="accumulator", galvanic_isolation=False)
    out["estimate"] = dataclasses.replace(s, is_estimate=True, calibration="TBD")
    return out


def _everything():
    for k in sorted(D.CATALOG):
        s = D.catalog(k)
        yield f"cat.{k}", _sensor(s)
        for v, sv in _variants(s).items():
            yield f"cat.{k}.{v}", {"chain": plain(D.signal_chain_findings(sv)), "doc": plain(D.documentation_findings(sv)),
                                   "integ": plain(D.integration_findings(sv)), "done": sv.completeness(),
                                   "can": plain(D.sensor_to_can(sv, 0x200))}
    yield "cat.override", plain(D.catalog("motor_temp", sample_rate_hz=25.0, owner="PT"))
    try:
        D.catalog("nope")
    except KeyError as e:
        yield "cat.unknown", str(e)
    for dlc in range(0, 9):
        for ext in (False, True):
            yield f"bits.{dlc}.{ext}", [D.can_frame_bits(dlc, extended=ext),
                                        D.can_frame_bits(dlc, extended=ext, worst_case_stuffing=False)]
    sensors = S.sample_sensors()
    msgs = [m for i, s in enumerate(sensors) if (m := D.sensor_to_can(s, 0x400 + i)) is not None]
    for m in msgs[:3]:
        yield f"msg.{m.name}", [m.bits(), m.bits(False), m.frame_time_s(500_000.0), m.frame_time_s(1e6, False)]
    for name, bus in (("sample", S.sample_bus()), ("slow", D.BusSpec(bitrate_bps=125_000.0)),
                      ("fast", D.BusSpec(bitrate_bps=1_000_000.0, extended_ids=True)),
                      ("tight", D.BusSpec(bitrate_bps=250_000.0, load_ok=0.01, load_warn=0.02, load_fail=0.04))):
        yield f"bus.{name}", plain(D.bus_load(msgs, bus))
        yield f"bus.{name}.x10", plain(D.bus_load([dataclasses.replace(m, rate_hz=m.rate_hz * 10) for m in msgs], bus))
    yield "bus.empty", plain(D.bus_load([], D.BusSpec()))
    pair = D.find_coolant_pair(D.cooling_package())
    yield "pair", plain(pair)
    yield "pair.none", plain(D.find_coolant_pair([D.catalog("motor_temp")]))
    if pair:
        a, b = pair
        for dt in (2.0, 8.0, 0.5):
            for flow in (None, 20.0):
                for mp in (False, True):
                    yield f"dt.{dt}.{flow}.{mp}", plain(D.delta_t_budget(a, b, expected_delta_t_k=dt, flow_lpm=flow,
                                                                          matched_pair=mp))
        yield "dt.unanswered", plain(D.delta_t_budget(dataclasses.replace(a, accuracy_eu=None), b,
                                                      expected_delta_t_k=5.0))
    for name, rails in (("sample", S.sample_rails()), ("default", D.default_rails()),
                        ("tiny", {"5V": D.Rail("5V", 5.0, capacity_ma=20.0, fuse_a=0.05)})):
        yield f"power.{name}", plain(D.power_budget(sensors, rails))
    for name, lg in (("sample", S.sample_logger()), ("small", D.LoggerSpec(storage_mb=1.0, session_minutes=60.0)),
                     ("default", D.LoggerSpec())):
        yield f"storage.{name}", plain(D.storage_budget(sensors, lg))
    for link in (D.UartLink(), D.UartLink(baud=9600, parity="even", stop_bits=2, frame_bytes=40),
                 D.UartLink(baud=19200, data_bits=7, parity="odd", frame_bytes=12, frame_rate_hz=50.0)):
        yield f"uart.{link.baud}.{link.parity}", [link.bits_per_byte(), link.byte_time_s(), link.frame_time_s(),
                                                  link.utilisation()]
    sig = [D.BmsSignal("v", 16, "V", 0.1, rate_hz=10.0, critical=True), D.BmsSignal("i", 16, "A", 0.1, -3200, 50.0, True),
           D.BmsSignal("soc", 8, "%", 0.5, rate_hz=1.0), D.BmsSignal("t", 12, "degC"), D.BmsSignal("blk", 64, rate_hz=10.0),
           D.BmsSignal("huge", 80)]
    yield "pack", _try(D.pack_signals, sig[:5])
    yield "pack.too_wide", _try(D.pack_signals, sig)
    yield "pack.ext", plain(D.pack_signals(sig[:4], base_id=0x18FF0000, extended=True, default_rate_hz=5.0, producer="x"))
    yield "bridge.sample", plain(S.sample_bridge())
    yield "bridge.refused", plain(D.plan_bms_bridge(D.UartLink(frame_bytes=20), []))
    yield "bridge.fits", _try(D.plan_bms_bridge, D.UartLink(baud=115_200, frame_bytes=20, frame_rate_hz=10.0), sig[:3],
                              isolated=None, bus=D.BusSpec())
    yield "bridge.not_isolated", plain(D.plan_bms_bridge(D.UartLink(frame_bytes=None), sig[:2], isolated=False))
    for name, kw in (("sample", None), ("bare", dict(sensors=[D.catalog("motor_temp")])),
                     ("cooling", dict(sensors=D.cooling_package(), expected_delta_t_k=6.0, flow_lpm=18.0,
                                      matched_pair=True, rails=D.default_rails(), logger=D.LoggerSpec())),
                     ("empty", dict(sensors=[]))):
        p = S.sample_plan() if kw is None else D.plan(**kw)
        yield f"plan.{name}", {"plan": plain(p), "blocking": plain(p.blocking()), "actions": plain(p.subteam_actions()),
                               "warn": plain(p.by_severity(D.Severity.WARN)), "md": p.to_markdown(), "csv": p.to_csv()}
    yield "provenance", plain(D.PROVENANCE)
    yield from _edges(msgs, sensors, sig)


def _edges(msgs, sensors, sig):
    """Scenarios the sample plan never reaches: every finding branch and the boundaries between them."""
    rep = dataclasses.replace
    yield "rails.default", plain(D.default_rails())
    # bus: duplicate and out-of-range identifiers, the identifier limits themselves, idle and slow messages
    m0 = msgs[0]
    odd = [m0, rep(msgs[1], can_id=m0.can_id), rep(msgs[2], can_id=0), rep(m0, name="top11", can_id=0x7FF),
           rep(m0, name="over11", can_id=0x800), rep(m0, name="neg", can_id=-1),
           rep(m0, name="top29", can_id=0x1FFFFFFF, extended=True), rep(m0, name="over29", can_id=0x20000000, extended=True),
           rep(m0, name="idle", can_id=0x500, rate_hz=0.0), rep(m0, name="slow", can_id=0x501, rate_hz=0.5)]
    yield "bus.odd", plain(D.bus_load(odd, D.BusSpec()))
    yield "bus.flood", plain(D.bus_load([rep(m, rate_hz=m.rate_hz * 200) for m in msgs], D.BusSpec(bitrate_bps=125_000.0)))
    load = D.bus_load(msgs, D.BusSpec()).load
    for name, kw in (("at_fail", dict(load_ok=load / 4, load_warn=load / 2, load_fail=load)),
                     ("at_warn", dict(load_ok=load / 4, load_warn=load, load_fail=load * 2)),
                     ("at_ok", dict(load_ok=load, load_warn=load * 2, load_fail=load * 4))):
        yield f"bus.{name}", plain(D.bus_load(msgs, D.BusSpec(**kw)))
    # power: tight, exactly 80 % and 100 %, over, voltage at and past the 0.5 V tolerance, unassigned and undeclared
    ana = rep(D.catalog("coolant_temp_in"), supply_v=5.0, supply_rail="5V")
    rails = {"5V": D.Rail("5V", 5.0, capacity_ma=100.0), "12V": D.Rail("12V", 12.0, capacity_ma=None)}
    for ma in (85.0, 80.0, 100.0, 120.0, 10.0):
        yield f"power.draw.{ma}", plain(D.power_budget([rep(ana, current_ma=ma)], rails))
    yield "power.volts", plain(D.power_budget([rep(ana, key=f"v{v}", name=f"v{v}", current_ma=1.0, supply_v=v)
                                               for v in (5.5, 5.6, 4.4, 4.5)], rails))
    yield "power.unassigned", plain(D.power_budget([rep(ana, current_ma=5.0, supply_rail="9V"),
                                                    rep(ana, current_ma=5.0, supply_rail=None)], rails))
    for n in (4, 5):
        yield f"power.undeclared.{n}", plain(D.power_budget([rep(ana, key=f"u{i}", name=f"u{i}", current_ma=None)
                                                             for i in range(n)], rails))
    bus_dev = D.catalog("inverter_temp")
    yield "power.bus_device", plain(D.power_budget([rep(bus_dev, current_ma=None, supply_rail=None),
                                                    rep(bus_dev, current_ma=None, supply_rail="5V"),
                                                    rep(ana, current_ma=3.0, supply_rail="12V", supply_v=12.0)], rails))
    # storage: tight, exactly full, over, the 2-byte payload default and undeclared rates
    sess = D.storage_budget(sensors, D.LoggerSpec(storage_mb=1.0)).session_mb
    for name, mb in (("tight", sess / 0.85), ("full", sess), ("over", sess / 1.5), ("roomy", sess * 10)):
        yield f"storage.{name}", plain(D.storage_budget(sensors, D.LoggerSpec(storage_mb=mb)))
    yield "storage.payload", plain(D.storage_budget([rep(ana, payload_bytes=None, sample_rate_hz=100.0),
                                                     rep(ana, payload_bytes=8, sample_rate_hz=100.0),
                                                     rep(ana, sample_rate_hz=None), rep(ana, sample_rate_hz=None)],
                                                    D.LoggerSpec(storage_mb=1.0)))
    # UART bridge: tight, exactly full, exactly at the usable fraction, signals faster than the frame, no frame rate
    for name, link in (("tight", D.UartLink(baud=9600, frame_bytes=80, frame_rate_hz=10.0)),
                       ("full", D.UartLink(baud=9600, frame_bytes=96, frame_rate_hz=10.0)),
                       ("usable", D.UartLink(baud=9600, frame_bytes=96, frame_rate_hz=8.0)),
                       ("no_rate", D.UartLink(baud=9600, frame_bytes=20, frame_rate_hz=None)),
                       ("zero_rate", D.UartLink(baud=9600, frame_bytes=20, frame_rate_hz=0.0))):
        yield f"bridge.{name}", _try(D.plan_bms_bridge, link, sig[:3], isolated=True, bus=D.BusSpec())
    fast = [D.BmsSignal(f"f{i}", 8, rate_hz=50.0) for i in range(5)] + [D.BmsSignal("same", 8, rate_hz=10.0)]
    yield "bridge.too_fast", _try(D.plan_bms_bridge, D.UartLink(baud=115_200, frame_bytes=20, frame_rate_hz=10.0), fast,
                                  isolated=True, bus=D.BusSpec(), parse_overhead_s=0.002)
    yield "pack.exact64", _try(D.pack_signals, [D.BmsSignal(f"q{i}", 16, rate_hz=10.0) for i in range(4)] +
                               [D.BmsSignal("r", 12, rate_hz=10.0)])
    # signal chain: filter above Nyquist, exactly at it, below the bandwidth
    mt = D.catalog("motor_temp")
    for name, kw in (("above", dict(sample_rate_hz=100.0, signal_bandwidth_hz=10.0, antialias_cutoff_hz=80.0)),
                     ("at_nyq", dict(sample_rate_hz=100.0, signal_bandwidth_hz=10.0, antialias_cutoff_hz=50.0)),
                     ("below_bw", dict(sample_rate_hz=100.0, signal_bandwidth_hz=10.0, antialias_cutoff_hz=5.0)),
                     ("at_bw", dict(sample_rate_hz=100.0, signal_bandwidth_hz=10.0, antialias_cutoff_hz=10.0)),
                     ("no_bw", dict(sample_rate_hz=100.0, signal_bandwidth_hz=0.0, antialias_cutoff_hz=10.0)),
                     ("fine", dict(adc_bits=24, range_min_eu=0.0, range_max_eu=1.0, accuracy_eu=1.0))):
        sv = rep(mt, **kw)
        yield f"chain.{name}", [plain(D.signal_chain_findings(sv)), plain(D.integration_findings(sv))]
    for name, kw in (("nowhere", dict(location="nowhere")), ("ts_isolated", dict(location="accumulator",
                                                                                   galvanic_isolation=True))):
        yield f"integ.{name}", plain(D.integration_findings(rep(mt, **kw)))
    # coolant pair: outlet listed first, names without in/out, a single loop sensor
    cp = D.cooling_package()
    loop = [s for s in cp if s.location == "coolant_loop" and s.unit == "degC"]
    yield "pair.reversed", plain(D.find_coolant_pair(loop[::-1]))
    yield "pair.unnamed", plain(D.find_coolant_pair([rep(s, key=f"t{i}") for i, s in enumerate(loop)][::-1]))
    yield "pair.both_in", plain(D.find_coolant_pair([rep(loop[0], key="in_a"), rep(loop[0], key="in_b")]))
    # plan: an undeclared rate, extra messages, extended identifiers; markdown with yes/no cells and a floor
    pl = D.plan([rep(mt, sample_rate_hz=None), rep(mt, key="m2", name="m2", galvanic_isolation=True,
                                                   is_estimate=False)] + cp,
                bus=D.BusSpec(extended_ids=True), extra_messages=[m0], rails=D.default_rails(),
                logger=D.LoggerSpec(), expected_delta_t_k=6.0)
    yield "plan.edges", {"plan": plain(pl), "md": pl.to_markdown(), "csv": pl.to_csv()}
    yield "bits.bad", [_try(D.can_frame_bits, 9), _try(D.can_frame_bits, -1)]
    yield "range", [_try(rep, mt, range_min_eu=5.0, range_max_eu=1.0), _try(lambda: rep(mt, range_min_eu=2.0,
                                                                                         range_max_eu=2.0).as_dict())]
    yield "no_output", plain(rep(mt, output=None).as_dict())
    yield "storage.zero", plain(D.storage_budget(sensors, D.LoggerSpec(storage_mb=0.0)))
    yield "pack.more", [_try(D.pack_signals, [D.BmsSignal("w", 65)]), _try(D.pack_signals, [D.BmsSignal("a", 32),
                                                                                           D.BmsSignal("b", 33)]),
                        _try(D.pack_signals, [D.BmsSignal("o", 17, rate_hz=5.0)], extended=True, base_id=0x18FF0000)]
    yield "to_can", [plain(D.sensor_to_can(rep(ana, payload_bytes=pb, sample_rate_hz=10.0), 0x300))
                     for pb in (0, 1, 5, 9, None)]
    for name, link, sg, kw in (("refused_rate", D.UartLink(frame_bytes=20, frame_rate_hz=10.0), [], {}),
                               ("over", D.UartLink(baud=9600, frame_bytes=96, frame_rate_hz=15.0), sig[:2], {}),
                               ("no_bus", D.UartLink(baud=115_200, frame_bytes=20, frame_rate_hz=10.0), sig[:2], {}),
                               ("base", D.UartLink(baud=115_200, frame_bytes=20, frame_rate_hz=None),
                                [D.BmsSignal("x", 16), D.BmsSignal("y", 8)], {"base_id": 0x400, "bus": D.BusSpec()})):
        yield f"bridge2.{name}", _try(D.plan_bms_bridge, link, sg, isolated=True, **kw)
    for name, kw in (("two_missing", dict(sample_rate_hz=None, signal_bandwidth_hz=None)),
                     ("slow_bw", dict(sample_rate_hz=10.0, signal_bandwidth_hz=0.5, antialias_cutoff_hz=0.2))):
        yield f"chain2.{name}", plain(D.signal_chain_findings(rep(mt, **kw)))
    pl2 = D.plan(cp + [rep(mt, key="m3", name="m3", calibration="")])
    yield "plan.cooling_default", {"plan": plain(pl2), "md": pl2.to_markdown()}
    pl2.findings.append(D.Finding("orphan", D.Severity.WARN, "no owner", subsystems=[]))
    yield "plan.orphan_actions", plain(pl2.subteam_actions())
    yield "pack.flush_ext", _try(D.pack_signals, [D.BmsSignal("a", 17), D.BmsSignal("b", 50)], extended=True,
                                 producer="bms")


def test_every_sensor_bus_and_budget():
    check_lazy("daq_plan", _everything())
