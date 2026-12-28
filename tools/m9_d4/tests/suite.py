"""Predeclared expectations. Test inputs live only in memory or fresh folders."""

import copy
import traceback
from types import SimpleNamespace
from ..fixtures.synthetic import BASE, PARAM, fixture, raw, status, sync
from ..contract import (
    A,
    Audit,
    F,
    FAIL,
    IE,
    PASS,
    Q,
    S,
    T,
    V,
    W,
    hardware,
    load,
    np,
    profile,
    save,
    sha,
    tab,
    write,
)
from ..time_audit import Mirror, Guard, alive, select, content
from ..audit import statuses, sample, decode
from ..metrics import analyze, spectrum
from ..readers import events, evidence, ingest
from ..observer_replay import replay_checks
from ..__main__ import allocate


def run_tests(out):
    folder = out / "人工 空格" / ("长路径" * 16)
    rows = fixture(folder)
    results = []
    cases = []

    def expect(title, expected, fn):
        cases.append((title, expected, fn))

    def scan(mutations=None, key="C1", writers=None, mode=1):
        a = Audit(out)
        a.identity = "synthetic_test_only"
        a.kind = "CSV"
        a.h = PARAM
        a.rows = [status(mode=mode) | (mutations or {})]
        a.writers = writers or []
        statuses(a)
        return next(c["verdict"] for c in a.checks if c["check_id"] == key)

    def config(**kw):
        h = PARAM | kw
        if None in kw.values():
            h = {k: v for k, v in h.items() if v != None}
        if "parameter_set_sha256" not in kw:
            h["parameter_set_sha256"] = profile.digest(h)
        return hardware(dict(hardware=h, enable_control_output=False, use_sim_time=False, mode=0))

    def reject(call):
        try:
            call()
        except (ValueError, KeyError, FileExistsError, TypeError):
            return FAIL
        return PASS

    def machine():
        m = Mirror(PARAM)
        for r in copy.deepcopy(rows[:20]):
            m.feed(r)
        return m

    def switch():
        m = machine()
        for i in (0, 1):
            m.feed(dict(topic="mode", mode=i, wall_us=1160000, steady_us=1160000))
            if m.mode != i or m.running or m.g.current or m.held or any(m.hist.values()) or not m.g.high:
                return FAIL
        return PASS

    def trusted():
        g = Guard()
        g.observe(sync(BASE))
        g.observe(sync(BASE + 100000))
        return g

    def send(t, **kw):
        return trusted().accept(raw(W, 1200000) | dict(timestamp_sample=t) | kw, 150000)

    def repeat(t, k=W):
        g = trusted()
        g.accept(raw(k, 1200000), 150000)
        v = g.accept(
            (
                raw(k, 1210000) | dict(timestamp_sample=t, timestamp=t)
                if k == S
                else raw(k, 1210000) | dict(timestamp_sample=t)
            ),
            150000,
        )
        if k == S:
            return (v, g.ready)
        return v, bool(g.current.get(k, {}).get("_expiry", (0, 0, 0))[2] == 1200000)

    def data(topic, **kwargs):
        return content(topic, raw(topic, 1200000) | kwargs)

    def pair(**kw):
        r = (
            status()
            | dict(
                _row=1,
                position_eso_timestamp_sample=BASE,
                position_eso_thrust_timestamp_sample=BASE,
                position_eso_attitude_timestamp_sample=BASE,
                position_eso_status=1,
                position_eso_dt_s=0.01,
            )
            | kw
        )
        return sample(r, "position", PARAM)["violations"]

    def held():
        m = machine()
        prev = m.held[V][1]
        m.g.current[F] = raw(F, 1145000) | {"_expiry": (1295000, 1295000, 1145000)}
        m.hist[F].append(m.g.current[F])
        prev["_expiry"] = (1140000, 1140000, 1130000)
        m.evaluate(1150000, 1150000)
        return (m.timing, m.running, bool(m.held), any(m.hist.values()))

    def dt_bad():
        m = machine()
        decision = m.feed(raw(W, 1131999))
        return decision, m.faults, bool(m.held)

    def counter():
        m = machine()
        m.feed(raw(V, 1140000) | dict(xy_reset_counter=2, vz_reset_counter=2))
        return (m.reset, m.resets, m.running)

    def lost():
        m = machine()
        m.feed(raw(T, 3900000))
        return m.g.ready, len(m.g.current), len(m.g.high), m.reset

    def downsample():
        a = Audit(out)
        a.h = PARAM
        a.rows = [status(), status(BASE + 20000) | dict(eso_update_count=4)]
        statuses(a)
        replay_checks(a)
        return (a.summary["unverified_integrations"], a.summary["visible_distinct"])

    def missing():
        a = Audit(out)
        a.rows = [status()]
        statuses(a)
        replay_checks(a)
        return next(r["verdict"] for r in a.checks if r["check_id"] == "F2")

    def phase():
        a = Audit(out)
        a.rows = [status()]
        statuses(a)
        analyze(a, None)
        return a.tables["phases"][0]["excluded"] != ""

    def damaged():
        p = out / "截断.csv"
        write(p, "timestamp,active_mode,output_enabled\n1,1")
        return reject(lambda: list(events(p)))

    def identity(mix):
        p = folder / "status.csv"
        e = out / ("mix.json" if mix else "clock.json")
        save(
            e,
            dict(
                identity="hardware_mode1" if mix else "synthetic_test_only",
                domain="PX4",
                sha256={p.name: sha(p)},
            ),
        )
        a = Audit(out)
        ingest(a, p)
        if not mix:
            a.rows[0]["clock_domain"] = "bag_ns"
        evidence(a, p, SimpleNamespace(evidence=e, profile=None))
        statuses(a)
        return a.verdict()["evidence_completeness"]

    def stale():
        m = machine()
        m.feed(raw(V, 1140000) | dict(vxy_reset_counter=1))
        m.feed(status(1141000) | dict(wall_us=1141000, steady_us=1141000))
        m.feed(raw(Q, 1142000) | dict(timestamp_sample=1135000))
        return len(m.hist[Q]), len(m.held)

    def publisher(op, owner="eso"):
        return dict(event=op, publisher=owner, topic="/fmu/in/vehicle_command")

    expect("正常 Mode 0", PASS, lambda: scan(mode=0))
    expect("正常 Mode 1", PASS, lambda: scan())
    expect("0→1→0→1 清空并保留高水位", PASS, switch)
    expect("非法 Mode 2", FAIL, lambda: scan(dict(requested_mode=2)))
    expect("非法 Mode 3", FAIL, lambda: scan(dict(active_mode=3)))
    expect("使能输出", FAIL, lambda: scan(dict(output_enabled=1)))
    expect("ESO 推力非零", FAIL, lambda: scan(dict(thrust_setpoint_frd=[0, 0, -1e-12])))
    expect("ESO 力矩非零", FAIL, lambda: scan(dict(torque_setpoint_frd=[0, 1, 0])))
    expect("非法写端未发送", FAIL, lambda: scan(key="C2", writers=[publisher("create")]))
    expect("原生推力非零", PASS, lambda: scan(dict(native_thrust_setpoint_frd=[0, 0, -1])))
    expect("参数摘要错误", FAIL, lambda: reject(lambda: config(parameter_set_sha256="0" * 64)))
    expect("水印错误", FAIL, lambda: scan(dict(fixture_watermark="bad"), "D1"))
    expect("缺质量", FAIL, lambda: reject(lambda: config(mass_kg=None)))
    expect(
        "非法惯量",
        FAIL,
        lambda: reject(
            lambda: config(inertia_cg_frd_kg_m2=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 3.0])
        ),
    )
    expect("零分母", FAIL, lambda: reject(lambda: config(thrust_n_per_unit=0.0)))
    expect("零时间戳", "zero", lambda: send(0))
    expect("重复不续期", ("duplicate", True), lambda: repeat(1200000))
    expect("回退", ("regression", False), lambda: repeat(1199999))
    expect("未来", "future", lambda: send(1200001, timestamp=1200001))
    expect("新发布旧采样", "old", lambda: send(1049999))
    expect("失信清高水位", (False, 0, 0, 32), lost)
    expect("一次对时", "pending", lambda: Guard().observe(sync(BASE)))
    expect("RTT 等于 10 ms", "RTT", lambda: Guard().observe(sync(BASE, round_trip_time=10000)))
    expect("偏移残差", "residual", lambda: Guard().observe(sync(BASE, estimated_offset=-494999)))
    expect("跨 epoch", "epoch", lambda: send(999999))
    expect("保持过期不被新项覆盖", (True, False, False, False), held)
    expect("配对等于 60 ms", [], lambda: pair(position_eso_thrust_timestamp_sample=940000))
    expect("dt 小于下限", ("pair_or_dt", 1, False), dt_bad)
    expect("EKF 多计数器复位", (9, 1, False), counter)
    expect("四元数无效", "quaternion", lambda: data(Q, q=[0] * 4))
    expect("角速度 NaN", "nonfinite", lambda: data(W, xyz=[0, 0, np.nan]))
    expect("分配残差异常", "nonfinite", lambda: data(A, unallocated_torque=[0, np.nan, 0]))
    expect("停机掩码", "motor_stop_mask", lambda: data(A, motor_stop_mask=2))
    expect("传感器超时", False, lambda: machine().evaluate(1290001, 1290001))
    expect("Commander 回退需重新建信", ("regression", False), lambda: repeat(1199999, S))
    expect("初始化 dt 非零", ["init"], lambda: pair(position_eso_status=0))
    expect(
        "失效未清估计",
        FAIL,
        lambda: scan(dict(input_valid=0, fault_flags=34, position_eso_h_v_ned_m_s=[1, 0, 0]), "G1"),
    )
    expect("诊断降采样", (4, 0), downsample)
    expect("缺逐拍证据", IE, missing)
    expect(
        "同戳可用顺序",
        [1190000, 1200000],
        lambda: [
            select([raw(T, 1190000), raw(T, 1200000)][:n], 1200000, 60000)["timestamp_sample"]
            for n in (1, 2)
        ],
    )
    expect("缺外扰真值", IE, lambda: truth_check(out))
    expect("截断", FAIL, damaged)
    expect("时钟混用", FAIL, lambda: identity(False))
    expect("冒称实机参数", FAIL, lambda: reject(lambda: config(identity="measured_frd")))
    expect("空积分窗口", True, phase)
    expect("门控有效无初始化", IE, missing)
    expect("仅部分写端记录", IE, lambda: scan(key="C2", writers=[publisher("message", "unknown")]))
    expect(
        "多位故障",
        ["FAULT_LOCAL_POSITION", "FAULT_ALLOCATOR_STATUS", "FAULT_TIMESTAMP"],
        lambda: decode(98, "FAULT"),
    )
    expect("恢复后拒绝旧历史", (0, 0), stale)
    expect("合成混入实机", FAIL, lambda: identity(True))
    expect("Offboard 准备", FAIL, lambda: scan(dict(offboard_preparing=1)))
    expect("控制消息", FAIL, lambda: scan(key="C2", writers=[publisher("publish")]))
    expect("其他节点写端", IE, lambda: scan(key="C2", writers=[publisher("publish", "other")]))
    expect("缺惯量", FAIL, lambda: reject(lambda: config(inertia_cg_frd_kg_m2=None)))
    expect("非有限分母", FAIL, lambda: reject(lambda: config(thrust_n_per_unit=np.inf)))
    expect("协议错误", "protocol", lambda: Guard().observe(sync(BASE, source_protocol=1)))
    expect("时龄等于 150 ms", "accepted", lambda: send(1050000))
    expect("采样晚于发布", "sample_after_pub", lambda: send(1200001))
    expect("配对超过 60 ms", ["pair"], lambda: pair(position_eso_attitude_timestamp_sample=939999))
    expect("未来配对", ["pair"], lambda: pair(position_eso_attitude_timestamp_sample=BASE + 1))
    expect("dt 上界", [], lambda: pair(position_eso_dt_s=0.05))
    expect("dt 下界", [], lambda: pair(position_eso_dt_s=0.002))
    expect("dt 超上界", ["dt"], lambda: pair(position_eso_dt_s=0.050001))
    expect("5 ms 偏移边界", "pending", lambda: Guard().observe(sync(BASE, estimated_offset=-495000)))
    expect("2.5 s 连续边界", True, lambda: trusted().continuous(3600000, 3600000))
    expect("双钟差超 5 ms", False, lambda: trusted().continuous(1205001, 1200000))
    expect(
        "偏移步进异常",
        "step",
        lambda: trusted().observe(sync(1300000, observed_offset=-490000, estimated_offset=-490000)),
    )
    expect(
        "单调预算耗尽", False, lambda: alive(dict(_expiry=(1200000, 1199999, 1000000)), 1200000, 1200000)
    )
    expect("建信前隔离", "untrusted", lambda: Guard().accept(raw(F, BASE), 150000))
    expect("拒绝覆盖", FAIL, lambda: reject(lambda: allocate(out, [])))
    expect("电机故障", "handled_motor_failure_mask", lambda: data(A, handled_motor_failure_mask=4))
    expect(
        "预检",
        "actuator_group_preflight_check_active",
        lambda: data(A, actuator_group_preflight_check_active=1),
    )
    expect("PX4 failsafe", "failsafe", lambda: data(S, failsafe=1))
    expect(
        "非等间隔光谱断段",
        True,
        lambda: "reason" in spectrum(np.r_[np.arange(50), 100 + np.arange(50)], np.ones((100, 3))),
    )
    expect("双钟间隔不足 100 ms", "progress", lambda: trusted().observe(sync(1199999)))
    expect("人工 L3 双路全流程", ("L3", 222, PASS, IE), lambda: integration(folder, out))
    expect("伪造保持使用", FAIL, lambda: trace_negative(folder, out, rows))
    expect("原始状态 CSV 正常", PASS, lambda: scan_csv(folder, out))
    expect(
        "命令发布别名", FAIL, lambda: scan(key="C2", writers=[publisher("publish", "/pregme_control")])
    )
    expect("状态向量 NaN", FAIL, lambda: scan(dict(attitude_eso_h_omega_frd_rad_s=[0, 0, np.nan]), "G1"))
    expect(
        "提前到达的旧配对未过期",
        True,
        lambda: alive(dict(_expiry=(1200000, 1200000, 1050000)), 1200000, 1200000),
    )
    expect("超时 1 μs 清信任", False, lambda: trusted().continuous(3600001, 3600001))
    expect("状态输出整列缺失", IE, lambda: partial(out))
    expect("倒退命令不得续期", ("regression", False), lambda: repeat(1199999, T))
    expect("非零原生力矩无违规", PASS, lambda: scan(dict(native_torque_setpoint_frd=[0.5, 0, 0.2])))
    expect("频谱非均匀时间", True, lambda: abs(peak() - 5) < 0.3)
    save(out / "expected.json", [dict(id=i, title=k, expected=v) for i, (k, v, _) in enumerate(cases, 1)])
    for i, (title, expected, fn) in enumerate(cases, 1):
        try:
            actual = fn()
        except Exception:
            actual = traceback.format_exc()
        results.append(dict(id=i, title=title, expected=expected, actual=actual, ok=actual == expected))
        if actual != expected:
            print(i, title, expected, actual)
    tab(out / "cases.csv", results)

    def misses(v):
        return sum(not r["ok"] for r in results if r["expected"] == v)

    report = dict(
        total=len(results),
        passed=sum(r["ok"] for r in results),
        missed_fail=misses(FAIL),
        false_alarm=misses(PASS),
        insufficient_errors=misses(IE),
        hard_fail_cases=sum(r["expected"] == FAIL for r in results),
    )
    print(report)
    save(out / "tests.json", report)
    return report["passed"] == len(results)


def truth_check(out):
    a = Audit(out)
    a.rows = [status()]
    statuses(a)
    analyze(a, None)
    return a.verdict()["observer_performance"]


def integration(folder, out):
    from ..__main__ import main

    dst = out / "L3"
    main(
        [
            "run",
            "--input",
            str(folder / "events.csv"),
            "--out",
            str(dst),
            "--evidence",
            str(folder / "evidence.json"),
            "--profile",
            str(folder / "P1.yaml"),
            "--phases",
            str(folder / "phases.csv"),
        ]
    )
    s = load(dst / "summary.json")
    v = load(dst / "verdict.json")
    return s["evidence"], s["proven_integrations"], v["readonly_safety"], v["hardware_acceptance"]


def trace_negative(folder, out, rows):
    dst = out / "negative"
    dst.mkdir()
    data = copy.deepcopy(rows)
    next(x for x in data if x.get("integrated"))["held_us"] = [5]
    tab(dst / "events.csv", data)
    e = load(folder / "evidence.json")
    e["sha256"]["events.csv"] = sha(dst / "events.csv")
    save(dst / "evidence.json", e)
    a = Audit(dst)
    ingest(a, dst / "events.csv")
    evidence(
        a, dst / "events.csv", SimpleNamespace(profile=folder / "P1.yaml", evidence=dst / "evidence.json")
    )
    statuses(a)
    replay_checks(a)
    return next(r["verdict"] for r in a.checks if r["check_id"] == "F2")


def scan_csv(folder, out):
    a = Audit(out)
    ingest(a, folder / "status.csv")
    statuses(a)
    return next(r["verdict"] for r in a.checks if r["check_id"] == "C1")


def partial(out):
    a = Audit(out)
    r = status()
    del r["torque_setpoint_frd"]
    a.rows = [r]
    statuses(a)
    return next(x["verdict"] for x in a.checks if x["check_id"] == "C1")


def peak():
    t = np.arange(500) * 0.01
    t += 0.0003 * np.cos(t)
    return spectrum(t, np.sin(10 * np.pi * t)[:, None])["peak_hz"][0]
