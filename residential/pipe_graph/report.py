"""Rebuild JSONs, per-riser CSV and an offline inspection view for a bundle."""
import argparse
import csv
import json
from pathlib import Path

from .replay import reconstruct
from .score import score


def dump(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")


def generate(root, dest, compare=None):
    folders = sorted(x for x in (root/"frames").glob("fleet-*") if x.is_dir())
    if not folders:
        raise ValueError("Expected frames/fleet-* directories")
    cases = [(f, None, f.name) for f in folders]
    order = {}
    for batch, cutoff in compare or ():
        if batch in order:
            raise ValueError("Only one cutoff per run")
        order[batch] = len(order)
        src = next((f for f in folders if f.name == batch), None)
        if src is None:
            raise ValueError("Unknown comparison run")
        cases.append((src, float(cutoff), src.name+"-low"))
    dest.mkdir(parents=True, exist_ok=False)
    for f, cutoff, key in cases:
        graph = reconstruct(f, cutoff)
        dump(dest/(key+".json"), graph)
    # Only after all graphs have been written do we open evaluation files.
    runs = []
    for f, cutoff, key in cases:
        source = root/"evaluation"/f.name
        path = dest/(key+".json")
        meta = json.loads((source/"source.json").read_text(encoding="utf8"))
        graph = json.loads(path.read_text(encoding="utf8"))
        stats = score(path, source/"reference.csv", source/"layout.json")
        dump(dest/(key+".score.json"), stats)
        runs.append(dict(graph=graph, score=stats, source=meta))
        print(key, stats["registered"], "/", stats["frames"], "RMSE %.2f cm" %
              (100*stats["rmse_m"]), "support %.2f%%" % (100*stats["support_ratio"]),
              "simulation exit", meta["simulation_exit"], flush=True)
    runs.sort(key=lambda r: (r["source"]["simulation_exit"],
                             order.get(r["score"]["run"], len(order)),
                             -r["score"]["risers_matched"], r["graph"]["before_s"] is not None,
                             r["score"]["frames"]))
    with (dest/"risers.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        out = csv.writer(stream)
        out.writerow(["run", "before_s", "simulation_exit", "riser", "axis", "tee", "observed_m",
                      "total_m", "axis_error_m", "radius_error_m"])
        for r in runs:
            for a in r["score"]["risers"]:
                out.writerow([r["score"]["run"], r["graph"]["before_s"], r["source"]["simulation_exit"], a["id"],
                              a["axis"], a["tee"], a["observed_m"], round(a["length"], 5),
                              a.get("axis_error_m"), a.get("radius_error_m")])
    with (dest/"gaps.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        out = csv.writer(stream)
        out.writerow(["run", "before_s", "simulation_exit", "side", "riser", "from_z_m", "to_z_m", "length_m"])
        for r in runs:
            for a in r["score"]["risers"]:
                for lo, hi in a["gaps"]:
                    out.writerow([r["score"]["run"], r["graph"]["before_s"], r["source"]["simulation_exit"],
                                  r["score"]["side"], a["id"], lo, hi, round(hi-lo, 5)])
    template = Path(__file__).with_name("view.html").read_text(encoding="utf8")
    payload = json.dumps(runs, ensure_ascii=False, allow_nan=False).replace("<", r"\u003c")
    (dest/"Review.html").write_text(template.replace("__RUN_DATA__", payload), encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("new_directory", type=Path)
    parser.add_argument("--compare", action="append", nargs=2, metavar=("BATCH", "BEFORE_SECONDS"))
    args = parser.parse_args()
    generate(args.root, args.new_directory, args.compare)
