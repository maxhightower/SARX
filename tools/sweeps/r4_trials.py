#!/usr/bin/env python3
"""R4 predeclared injury-timing trials (see evidence/sarx_4r/r4/protocol.md)."""
import csv, json, os, subprocess, sys
root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
exe, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
base = json.load(open(os.path.join(root, "scenarios/s4g_b_knee_e350.json")))
rows = []
for energy in (250, 350, 500):
    for t in (2.5, 2.75, 3.0, 3.25, 3.5, 3.75, 4.0):
        res = {}
        for mode in ("adaptive", "ablation"):
            d = json.loads(json.dumps(base))
            d["schema"] = os.path.join(root, "assets/anatomy/sarx_brawler.json")
            d["name"] = f"r4_e{energy}_t{t:.2f}_{mode}"
            for e in d["events"]:
                if "damage" in e:
                    e["t"] = t; e["damage"]["energy"] = energy; e["label"] = f"crush knee_L {energy} J"
            d["controller"] = {"adapt": False} if mode == "ablation" else {}
            if os.environ.get("R4_HEEL_MARGIN"): d["controller"]["heel_margin"] = float(os.environ["R4_HEEL_MARGIN"])
            path = os.path.join(out, d["name"] + ".json")
            json.dump(d, open(path, "w"), indent=1)
            subprocess.run([exe, "run", path, "--out", out], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            s = json.load(open(os.path.join(out, d["name"] + ".summary.json")))
            tsv = list(csv.DictReader(open(os.path.join(out, d["name"] + ".tsv")), delimiter="\t"))
            pre = [float(r["balance_margin"]) for r in tsv if 0.5 < float(r["time"]) < t and r["mode"] == "walk"]
            fell = any(r["mode"] in ("falling", "down") for r in tsv)
            res[mode] = dict(fell=fell, dist=s["distance"], pre_margin=min(pre) if pre else float("nan"), slip=s["foot_slip_max"])
        a, b = res["adaptive"], res["ablation"]
        rows.append(dict(energy=energy, t=t, a_fell=a["fell"], b_fell=b["fell"], a_dist=a["dist"], b_dist=b["dist"],
                         pre_margin=a["pre_margin"], ok_nofall=not a["fell"], ok_dist=a["dist"] >= b["dist"] - 1e-9,
                         ok_margin=a["pre_margin"] >= -0.05))
        print(json.dumps(rows[-1]), flush=True)
json.dump(rows, open(os.path.join(out, "trials.json"), "w"), indent=1)
n = len(rows)
print(f"pairs {n}: no-fall {sum(r['ok_nofall'] for r in rows)}/{n}; adaptive>=ablation {sum(r['ok_dist'] for r in rows)}/{n}; pre-injury margin {sum(r['ok_margin'] for r in rows)}/{n}")
