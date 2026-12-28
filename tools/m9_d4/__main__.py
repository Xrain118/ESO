"""D4 CLI. No transport initialization or mutable source files."""

import argparse
import shlex
import sys
import traceback
from .contract import (
    Audit,
    C,
    D0,
    FAIL,
    HERE,
    IE,
    MSG,
    NE,
    PASS,
    PIN,
    Path,
    ROOT,
    SPEC,
    WARN,
    check,
    np,
    save,
    sha,
    write,
)
from .readers import ingest, evidence
from .audit import statuses
from .observer_replay import replay_checks
from .metrics import analyze
from .report import report


def allocate(path, inputs):
    out = path.resolve()
    check(not path.is_symlink(), "输出不可为符号链接")
    base = (ROOT / "output/m9-d4").resolve()
    check(base == ROOT / "output/m9-d4" and base in out.parents, "仅允许工作区 output/m9-d4 下的新目录")
    for f in inputs:
        check(f.exists(), "输入不存在 " + str(f))
        check(
            f.resolve() not in out.parents and out not in f.resolve().parents and f.resolve() != out,
            "输入输出重叠",
        )
    check(
        not any((q / "manifest.json").exists() for q in out.parents if q != ROOT and base in q.parents),
        "拒绝写入已有交付",
    )
    out.mkdir(parents=True, exist_ok=False)
    return out


def seal_run(out):
    files = sorted(p for p in out.rglob("*") if p.is_file())
    write(out / "SHA256SUMS.txt", "".join(f"{sha(p)}  {p.relative_to(out)}\n" for p in files))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("command", choices="inspect audit replay analyze report run test".split())
    for name in ("input", "profile", "phases", "evidence", "out", "contract"):
        ap.add_argument(
            "--" + name, type=Path, required=name == "out", default=SPEC if name == "contract" else None
        )
    args = ap.parse_args(argv)
    cmd = "PYTHONPATH=output/m9-d1/deps OPENBLAS_NUM_THREADS=1 python3 -B -m tools.m9_d4 " + shlex.join(
        sys.argv[1:] if argv == None else argv
    )
    out = None
    try:
        check(sha(args.contract) == PIN, "不支持的合同或摘要")
        check(args.command == "test" or args.input, "缺少 --input")
        out = allocate(
            args.out,
            [x for x in (args.input, args.profile, args.phases, args.evidence, args.contract) if x],
        )
        if args.command == "test":
            from .tests.suite import run_tests

            ok = run_tests(out)
            save(
                out / "manifest.json",
                dict(command=cmd, contract=PIN, tool_verification=PASS if ok else FAIL),
            )
            seal_run(out)
            return 0 if ok else 1
        a = Audit(out)
        p = args.input.resolve()
        if (
            (p / "standard/plan.json").exists()
            or p.suffix in (".json", ".npz")
            or (p / "sweep.csv").exists()
        ):
            from .history import d2, d3

            check(not args.profile and not args.evidence, "历史扫描不接受外部身份或参数覆盖")
            (d2 if (p / "sweep.csv").exists() else d3)(a, p)
        else:
            ingest(a, p)
            evidence(a, p, args)
            statuses(a)
            replay_checks(a)
        analyze(a, args.phases)
        a.file(MSG)
        for q in (
            D0 / "src/pregme_control/src/hardware_shadow.cpp",
            D0 / "src/pregme_core/src/safety_gate.cpp",
            D0 / "src/pregme_control/src/hardware_profile.cpp",
            D0 / "src/pregme_control/include/pregme_control/hardware_observer.hpp",
            D0 / "src/pregme_core/include/pregme_core/types.hpp",
        ):
            a.file(q)
        sources = {
            str(f): sha(f)
            for f in sorted(HERE.rglob("*"))
            if f.is_file() and f.suffix in (".py", ".cpp", ".json")
        }
        save(
            out / "input_inventory.json",
            dict(
                input=str(p),
                files=[dict(path=str(path), sha256=h) for path, h in a.files.items()],
                identity=a.identity,
                domain=a.domain,
                format=a.kind,
                per_stream=a.tables["time_audit"],
                profile=a.h,
                method=a.evidence.get("method", a.kind),
                software=a.evidence.get("software", "历史版本见来源清单"),
                messages=a.evidence.get("messages", "D0 v1.18 目标，历史 SITL 用旧版"),
                truncation=a.issues
                or ("序号闭合" if getattr(a, "trace_ok", False) else "未知，不能排除首尾截断"),
                same_process=getattr(a, "trace_ok", False),
            ),
        )
        v = report(a, cmd)
        save(
            out / "manifest.json",
            dict(
                command=cmd,
                version=C["version"],
                contract=PIN,
                python=sys.version,
                numpy=np.__version__,
                sources=sources,
                overall=v["overall"],
            ),
        )
        seal_run(out)
        print(out, v["overall"], v["hardware_acceptance"])
        return {FAIL: 2, IE: 3, NE: 3, WARN: 4, PASS: 0}.get(v["overall"], 3)
    except Exception as exc:
        if out:
            write(out / "error.txt", traceback.format_exc())
            seal_run(out)
        print("D4 运行失败", exc, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
