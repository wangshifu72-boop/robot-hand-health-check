"""Numeric table from results/scan_*/*.json -> results/table_raw.csv. No verdicts here."""
import json, glob, os, csv
vs=["3.5.0","3.9.0","3.17.0","4.0.1","4.2.0"]; rows=[]
def deep(s): return round(-min(s["rest"].values(),default=0),1)
def blocked(s):
    o=[]
    for t in s["travel"]:
        if "note" in t: continue
        if abs(t["len_on"]-t["len_off"])>.05: o.append(t["act"]+":"+t["side"])
    return o
def short(s): return [t["act"]+":"+t["side"] for t in s["travel"] if "note" not in t and abs(t["target"]-t["len_off"])>.05]
for f in sorted(glob.glob("results/scan_4.2.0/*.json")):
    b=os.path.basename(f); R={v:json.load(open(f"results/scan_{v}/{b}",encoding="utf-8")) for v in vs if os.path.exists(f"results/scan_{v}/{b}")}
    r=R["4.2.0"]; s=r["shipped"]; x=r.get("fixed_base")
    lim=[v for v in s["limits"].values() if v!="no limit"]
    rest={v:len(q["shipped"]["rest"]) for v,q in R.items()}
    rows.append(dict(model=b[:-5].removeprefix("up_"),mass_kg=s["mass"],rest_pairs=len(s["rest"]),rest_depth_mm=deep(s),hold_drift=s["hold_drift"],
      blocked_by_contact=len(blocked(s)),short_without_contact=len(short(s)),limit_over_max=round(max([max(v["over_lo"],v["over_hi"]) for v in lim],default=0),2),
      fixed_pairs=len(x["rest"]) if x else "n/a",fixed_depth_mm=deep(x) if x else "n/a",fixed_blocked=len(blocked(x)) if x else "n/a",fixed_drift=x["hold_drift"] if x else "n/a",versions=" ".join(R),rest_same_all_versions=len(set(rest.values()))==1))
w=csv.DictWriter(open("results/table_raw.csv","w",newline="",encoding="utf-8"),rows[0]); w.writeheader(); w.writerows(rows)
for r in rows: print(*r.values(),sep=" | ")
