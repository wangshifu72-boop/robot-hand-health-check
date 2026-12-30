"""Figure 1 as SVG: DexHand021 r_f_joint2_1 on two MuJoCo versions."""
import json
A=json.load(open("results/fig_3.17.0.json")); B=json.load(open("results/fig_4.2.0.json"))
W,H,l,r,t,b=640,250,52,110,16,40; X=lambda i:l+i/400*(W-l-r); Y=lambda v:H-b-v/.32*(H-t-b)
P=lambda q:"M"+" L".join(f"{X(i):.1f},{Y(v):.1f}" for i,v in enumerate(q))
s=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" font-family="Segoe UI, Arial, sans-serif" font-size="12" fill="#666666"><rect width="{W}" height="{H}" fill="#ffffff"/>']
for v in (0,.1,.2,.3): s.append(f'<line x1="{l}" x2="{W-r}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" stroke="#e5e5e5"/><text x="{l-8}" y="{Y(v)+4:.1f}" text-anchor="end">{v:.1f}</text>')
for ms in (0,100,200,300,400): s.append(f'<text x="{X(ms):.1f}" y="{H-b+18}" text-anchor="middle">{ms}</text>')
s.append(f'<text x="{(l+W-r)/2}" y="{H-4}" text-anchor="middle">time after the command (ms)</text><text transform="translate(13 {(t+H-b)/2}) rotate(-90)" text-anchor="middle">joint angle (rad)</text>')
for q,c,n in ((A,"#257de0","MuJoCo 3.17.0"),(B,"#f47230","MuJoCo 4.2.0")): s.append(f'<path d="{P(q)}" fill="none" stroke="{c}" stroke-width="2" stroke-linejoin="round"/><circle cx="{W-r+12}" cy="{Y(q[-1]):.1f}" r="4" fill="{c}"/><text x="{W-r+20}" y="{Y(q[-1])+4:.1f}" fill="#191919">{n}</text>')
s.append("</svg>"); open("docs/report/fig1.svg","w",encoding="utf-8").write("\n".join(s))
