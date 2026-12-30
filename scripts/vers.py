"""Compare scan results between MuJoCo versions."""
import json, glob, os
vs = ["3.3.0", "3.5.0", "3.9.0", "3.17.0", "4.0.1", "4.2.0"]
for f in sorted(os.path.basename(p) for p in glob.glob("results/scan_3.17.0/*.json")):
    R = {v: json.load(open(f"results/scan_{v}/{f}", encoding="utf-8")) for v in vs if os.path.exists(f"results/scan_{v}/{f}")}
    print("\n##", f, list(R))
    for tag in ("shipped", "fixed_base"):
        S = {v: r[tag] for v, r in R.items() if tag in r}
        if "4.2.0" not in S: continue
        print(" ", tag, "rest pairs", [len(s["rest"]) for s in S.values()], "hold", [s["hold_drift"] for s in S.values()], "peak", [s["random_peak_qvel"] for s in S.values()], "mass", {s["mass"] for s in S.values()})
        for i, t in enumerate(S["4.2.0"]["travel"]):
            x = [s["travel"][i].get("len_on") for s in S.values()]
            if None in x: continue
            if max(x) - min(x) > 0.02: print("    ", t["act"], t["side"], "target", t["target"], x)
        for j, w in S["4.2.0"]["limits"].items():
            if w == "no limit": continue
            x = [s["limits"][j]["over_hi"] for s in S.values()]
            if max(x) - min(x) > 0.02 + 0.1 * max(x): print("     limit", j, x)
