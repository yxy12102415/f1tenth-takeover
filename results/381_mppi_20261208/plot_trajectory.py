"""Recreate the moving-lead field figure. Requires NumPy, Matplotlib and Pillow."""
import csv
import json
from pathlib import Path

import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
import numpy as np
from PIL import Image

here = Path(__file__).resolve().parent
vehicle = here.parents[1] / "real_vehicle"
profile = vehicle / "candidate_cpp_gpu_20260909/ground_381_2_0_clean_straight_mppi_20261208/profile"
meta = json.loads((here / "summary.json").read_text())
trial = meta["on_vehicle"]
with (here / "trajectory.csv").open() as f:
    samples = list(csv.DictReader(f))

def trace(name):
    fields = ["time_from_motion_window_s", "s_m", "d_m"]
    return np.array([[float(r[k]) for k in fields] for r in samples if r["vehicle"] == name]).T

t, s, d = trace("F1")
lt, ls, ld = trace("lead")
cut = sum(row["phase"] == "before_cut" for row in samples if row["vehicle"] == "F1")
t_stop = trial["motion_window_to_stop_s"]
t_rejoin = trial["rejoin"]["time_from_motion_window_s"]
events = [trial[k]["position"] for k in ("rejoin", "stop", "final")]
rejoin, stop, final = [np.array([p["s_m"], p["d_m"]]) for p in events]
goal = np.array([meta["route_length_m"], 0.])
error = trial["final"]["endpoint_distance_m"]
assert np.isclose(np.linalg.norm(final-goal), error)
assert np.allclose([s[cut-1], d[cut-1]], stop, atol=1e-6)
assert np.allclose([s[-1], d[-1]], final, atol=1e-6)

# Map cell centres in the straight route's Frenet frame (381_2_0.yaml).
raw = np.asarray(Image.open(vehicle / "maps/381_2_0.pgm"))
iy, ix = np.where((1 - raw[::-1]/255.) > .65)
xy = np.c_[ix+.5, iy+.5]*.05 + [-2.55,-5.61]
x0, y0, yaw = np.loadtxt(profile / "route.csv", delimiter=",", skiprows=1)[0]
c, sn = np.cos(yaw), np.sin(yaw)
wall = (xy - [x0, y0]) @ np.array([[c,-sn],[sn,c]])

ink, blue, orange = "#162638", "#0066a5", "#c14d0a"
gray, green, pale = "#536779", "#007761", "#ced7e0"
mpl.rcParams.update({"font.family":"DejaVu Sans", "font.size":10, "axes.labelcolor":ink,
    "xtick.color":gray, "ytick.color":gray, "text.color":ink, "axes.edgecolor":"#a3b0b9",
    "axes.spines.right":False,"axes.spines.top":False,"pdf.fonttype":42,"axes.axisbelow":True,
    "axes.labelsize":10.5,"xtick.labelsize":9,"ytick.labelsize":9,"axes.titlepad":10})
fig = plt.figure(figsize=(11.4,7.2))
gs = fig.add_gridspec(2,2,height_ratios=[1.20,1],width_ratios=[1.35,1],
                      left=.085,right=.975,bottom=.10,top=.849,wspace=.25,hspace=.54)
a,b,e = fig.add_subplot(gs[0,:]),fig.add_subplot(gs[1,0]),fig.add_subplot(gs[1,1])
fig.text(.085,.956,"MPPI overtaking with a moving lead vehicle",weight="bold",size=15)
fig.text(.975,.956,"381 2.0   /   Field trial   /   8 Dec 2026",ha="right",size=10,color=gray)
for ax,title in zip([a,b,e],["(a)  Route-relative trajectories","(b)  Progress over time","(c)  Stopping position"]):
    ax.set_title(title,loc="left",fontsize=11,weight="bold",color=ink)
    ax.grid(color="#e4e9ed",linewidth=.6)
    ax.tick_params(length=3,pad=3)
for ax in (a,e):
    ax.set_xlabel("Distance along route, $s$ (m)")
    ax.set_ylabel("Lateral offset, $d$ (m)")
    ax.plot([0,goal[0]],[0,0],color=gray,ls=(0,(5,3)),lw=1.2)
    ax.plot(s[:cut],d[:cut],lw=2.1,color=blue)
    ax.plot(s[cut-1:],d[cut-1:],lw=2.1,color=blue,ls=(0,(2,1.6)))
    ax.plot(*goal,marker="x",ms=7,mew=2,color=ink)
    ax.plot(*final,marker="o",ms=6.6,color=blue,mec="white",mew=1,zorder=5)
    ax.plot(*stop,marker="s",ms=6,mew=1.4,mfc="white",color=blue,zorder=5)
a.set(xlim=(-.24,7.52),ylim=(-.97,1.03),yticks=[-.75,-.5,-.25,0,.25,.5,.75,1])
a.scatter(*wall.T,s=18,color=pale,marker="s",linewidths=0,clip_on=True,zorder=0)
a.plot(ls,ld,"o",mfc="white",color=orange,ms=4,mew=1.1)
a.plot(*rejoin,"D",ms=6,color=green,mec="white")
a.plot(s[0],d[0],"o",color=blue,ms=5)
a.add_patch(Rectangle((6.18,-.42),1.12,.56,lw=1,ls="--",ec=gray,fc="none"))
def label(ax,p,text,anchor,color=ink,align="center"):
    ax.annotate(text,xy=p,xytext=anchor,ha=align,va="center",fontsize=9.1,color=color,
                arrowprops=dict(arrowstyle="-",lw=.85,color=color,shrinkB=4))
label(a,(s[0],d[0]),"Start",(.19,.36))
label(a,(ls[-1],ld[-1]),"Last LiDAR association",(4.69,.50),orange)
label(a,rejoin,"Return plan selected",(5.04,-.79),green)
label(a,(7.3,.14),"Detail (c)",(6.92,.47))
a.xaxis.set_major_locator(ticker.MultipleLocator(1))
b.plot(t[:cut],s[:cut],lw=2.1,color=blue)
b.plot(t[cut-1:],s[cut-1:],lw=2.1,color=blue,ls=(0,(2,1.6)))
b.plot(lt,ls,"o",mfc="white",color=orange,ms=3.5,mew=1)
b.axhline(goal[0],color=gray,ls=(0,(5,3)),lw=1.1)
b.set(xlim=(-.18,13.7),ylim=(-.3,7.9),xlabel="Time since motion window opened (s)",ylabel="Route progress, $s$ (m)")
for x,y,m,col in [(t_rejoin,rejoin[0],"D",green),
                   (t_stop,stop[0],"s",blue)]:
    b.vlines(x,0,y,color=col,ls=":",lw=1)
    b.plot(x,y,m,ms=5.5,mfc="white" if m=="s" else green,mec=col)
b.text(12.9,7.28,"Route endpoint",ha="right",size=8.5,color=gray)
label(b,(t_stop,stop[0]),f"Stop requested\n{t_stop:.2f} s",(10.,4.6),blue)
b.text(t_rejoin-.26,1.0,f"{t_rejoin:.2f} s",ha="right",color=green,fontsize=9)
e.set(xlim=(6.18,7.30),ylim=(-.42,.14))
e.xaxis.set_major_locator(ticker.MultipleLocator(.2))
e.yaxis.set_major_locator(ticker.MultipleLocator(.1))
e.set_aspect("equal",adjustable="box")
e.plot(*np.array([final,goal]).T,color=ink,lw=1.2,ls=":")
label(e,stop,"Stop request",(6.37,-.37),blue)
label(e,final,"At rest",(6.68,.085),blue)
label(e,goal,"Goal",(7.19,.085))
label(e,(final+goal)/2,f"Endpoint error\n{100*error:.1f} cm",(7.02,-.26))
handles=[Line2D([],[],color=blue,lw=2,label="F1 position estimate"),
         Line2D([],[],color=blue,lw=2,ls=(0,(2,1.6)),label="After stop request"),
         Line2D([],[],marker="o",color=orange,mfc="white",ls="none",ms=5,label="Lead vehicle (LiDAR)"),
         Line2D([],[],color=gray,ls="--",label="Reference line (a, c)"),
         Patch(fc=pale,label="Mapped obstacles")]
fig.legend(handles=handles,loc="upper center",bbox_to_anchor=(.53,.945),ncol=5,frameon=False,fontsize=9.3,handlelength=2,columnspacing=1.7)
for ext in ["png","pdf"]:
    fig.savefig(here / ("trajectory."+ext),dpi=300,facecolor="white")
