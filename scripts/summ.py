"""Print the notable rows of scan json files. usage: summ.py file.json ..."""
import json, sys
for f in sys.argv[1:]:
    r = json.load(open(f, encoding="utf-8"))
    print("\n#####", r["model"], "mujoco", r["mujoco"], "nu", r["nu"], "removed", r["removed"])
    for tag in ("shipped", "fixed_base"):
        s = r.get(tag)
        if not s: continue
        print(f"[{tag}] mass {s['mass']} rest {s['rest']} hold_drift {s['hold_drift']} ({s['hold_joint']}) peak_qvel {s['random_peak_qvel']} warn {s['warnings']}")
        for t in s["travel"]:
            if "note" in t: print("  ", t); continue
            span = max(abs(t["target"] - t["len_off"]), abs(t["target"] - t["len_on"]))
            if span > 0.03 or abs(t["len_on"] - t["len_off"]) > 0.03:
                print(f"   {t['act']} {t['side']} target {t['target']} off {t['len_off']} on {t['len_on']} F {t['force_off']}/{t['force_on']} {t['pairs']}")
        ov = [(k, v) for k, v in s["limits"].items() if v == "no limit" or max(v["over_lo"], v["over_hi"]) > 0.03]
        for k, v in ov: print("   limit", k, v)
