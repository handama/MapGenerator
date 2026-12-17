"""把冻结批次的失败日志索引到文档。仅读取实际运行结果，不改动生成器和样本。"""

import argparse
import csv
import json
import re
from datetime import datetime
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "Release" / "TransportValidation" / "runs"
LEDGER = ROOT / "docs" / "交通系统失败记录.tsv"
HEADER = ("时间", "批次", "样本", "原种子", "水密度", "范围", "停止阶段", "上一完成阶段",
          "曲线", "日志坐标（按出现顺序）", "原始错误", "现场目录（相对项目）")


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        yield from csv.DictReader(stream, delimiter="\t")


def failures(batch):
    for record in rows(RUNS / batch / "report.tsv"):
        folder = RUNS / batch / record["id"]
        reports = []
        for stage, error, success in (
            ("audit-network", "network-audit-failure.log", "checked-network.json"),
            ("audit-traffic", "traffic-failed.log", "traffic-audit.json"),
        ):
            diagnostic = folder / error
            if diagnostic.exists() and not (folder / success).exists():
                lines = diagnostic.read_text("utf-8-sig", errors="replace").splitlines()
                reason = next((line for line in reversed(lines) if line.strip()), "")
                if not reason:
                    raise ValueError(f"缺少复核失败说明 {diagnostic}")
                reports.append((stage, reason, diagnostic))
        published = record["exit"] == "0"
        audit = folder / "audit.json"
        if published and audit.exists():
            result = json.loads(audit.read_text("utf-8-sig"))
            issues = [i for i in result["issues"] if i["hard"]]
            if len(issues) != result["hard_errors"]:
                raise ValueError(f"回读统计与明细不一致 {folder}")
            if issues:
                reason = " ".join(f"{i['code']}({i['x']},{i['y']})" for i in issues)
                reports.append(("audit-yrm", reason, folder / "run.log"))
        if published and not reports:
            continue
        args = json.loads((folder / "argv.json").read_text("utf-8-sig"))
        log = folder / "run.log"
        if args[args.index("--user-seed") + 1] != record["seed"]:
            raise ValueError(f"请核实种子或停止信息 {folder}")
        if not published:
            messages = re.findall(r"^RESULT failed stage=(\S+) reason=(.+)$",
                                  log.read_text("utf-8-sig", errors="replace"), re.M)
            if len(messages) != 1:
                raise ValueError(f"无法唯一确定停止信息 {folder}")
            reports.append((*messages[0], log))
        pipeline = folder / "pipeline.tsv"
        done = [r["stage"] for r in rows(pipeline) if r["status"] == "done"] if pipeline.exists() else []
        for stage, reason, source in reports:
            contours = re.findall(r"\bcontour (\d+)", reason)
            points = re.findall(r"\(-?\d+,\s*-?\d+\)", reason)
            when = datetime.fromtimestamp(source.stat().st_mtime).isoformat(timespec="seconds")
            yield dict(zip(HEADER, (
                when, batch, record["id"], record["seed"], args[args.index("--water") + 1],
                "规划" if "--plan-only" in args else "整图", stage, done[-1] if done else "",
                " ".join(contours), " ".join(points), reason, folder.relative_to(ROOT).as_posix(),
            )))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batches", nargs="+", help="包含 report.tsv 的批次目录名")
    args = parser.parse_args()
    saved = list(rows(LEDGER)) if LEDGER.exists() else []
    index = {(r["批次"], r["样本"], r["停止阶段"]): r for r in saved}
    for batch in args.batches:
        for row in failures(batch):
            key = batch, row["样本"], row["停止阶段"]
            if index.setdefault(key, row) != row:
                raise ValueError(f"原始现场已变化，请保留原记录并另存新批次 {key}")
    if len(index) != len(saved):
        temp = LEDGER.with_suffix(".tsv.tmp")
        with temp.open("w", encoding="utf-8-sig", newline="") as stream:
            writer = csv.DictWriter(stream, HEADER, delimiter="\t")
            writer.writeheader()
            writer.writerows(sorted(index.values(), key=lambda r: (r["时间"], r["批次"], r["样本"])))
        temp.replace(LEDGER)
    print(f"新增 {len(index) - len(saved)} 条，累计 {len(index)} 条失败现场")


if __name__ == "__main__":
    main()
