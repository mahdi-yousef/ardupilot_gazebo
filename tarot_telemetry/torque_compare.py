#!/usr/bin/env python3
"""Compare measured and reconstructed Tarot rotor moments, in body FRD."""
import json
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd
from pymavlink import mavutil
from prepare import RUNS


def dot(a,b):
    return np.sum(a*b,axis=-1)


def unit(v):
    return v / np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1e-30)


def coefficients(session):
    tree=ET.parse(next((session/"models").glob("*/model.sdf")))
    blades=sorted(tree.findall(".//plugin[@name='gz::sim::systems::TarotLiftDrag']"),
                  key=lambda b:(int(b.findtext("telemetry_rotor")),int(b.findtext("telemetry_blade"))))
    if len(blades)!=16:
        raise ValueError("Expected 16 blade plugins in the recording manifest.")
    p={k:np.array([float(b.findtext(k)) for b in blades]) for k in
       ("a0","alpha_stall","cla","cla_stall","cda","cda_stall","cma","cma_stall","area","air_density")}
    for k in ("forward","upward","cp"):
        p[k]=np.array([[float(x) for x in b.findtext(k).split()] for b in blades])
    fit=json.loads((session/"fit.json").read_text())
    p["fit"]=np.array([fit[b.findtext("link_name")] for b in blades])
    return p


def reconstruct(rows,p):
    # Each complete sample contains both blades of all rotors in physical index order.
    index=(2*rows.rotor+rows.blade).to_numpy().reshape(-1,16)
    times=rows.sim_us.to_numpy().reshape(-1,16)
    if not (np.all(index==np.arange(16)) and np.all(times==times[:,:1])):
        raise ValueError("Incomplete or shuffled blade samples.")
    def cols(names):
        return rows[names.split()].to_numpy().reshape(len(index),16,-1)
    v=cols("vx vy vz")
    hub=cols("hx hy hz")
    q=cols("qw qx qy qz")
    def rotate(local):
        t=2*np.cross(q[:,:,1:],local)
        return local+q[:,:,:1]*t+np.cross(q[:,:,1:],t)
    forward=rotate(unit(p["forward"]))
    upward=rotate(unit(p["upward"]))
    span=unit(np.cross(forward,upward))
    plane=v-span*dot(span,v)[:,:,None]
    drag=-unit(plane)
    lift=unit(np.cross(span,plane))
    angle=np.arccos(np.clip(dot(lift,upward),-1,1))
    alpha=p["a0"]+np.where(dot(lift,forward)>=0,angle,-angle)
    alpha=np.where(alpha>np.pi/2,alpha-np.pi,alpha)
    alpha=np.where(alpha< -np.pi/2,alpha+np.pi,alpha)
    stall=p["alpha_stall"]
    inside=np.clip(alpha,-stall,stall)
    def slope(k):
        val=p[k]*inside+p[k+"_stall"]*(alpha-inside)
        if k=="cda":
            return np.abs(val)
        return np.where(alpha>stall,np.maximum(val,0),np.where(alpha< -stall,np.minimum(val,0),val))
    sweep=1-np.clip(dot(span,unit(v)),-1,1)**2
    scale=.5*p["air_density"]*p["area"]*dot(plane,plane)*sweep
    scale=np.where((np.linalg.norm(v,axis=2)>.01)&(dot(forward,v)>0),scale,0)
    force=scale[:,:,None]*(slope("cla")[:,:,None]*lift+slope("cda")[:,:,None]*drag)
    aero=np.cross(hub+rotate(p["cp"]),force)+(scale*slope("cma"))[:,:,None]*span
    shaft=rotate(np.array([0.,0.,1.]))[:,::2]
    omega=cols("omega")[:,::2]
    kf,kq=p["fit"][::2].T
    fit_force=kf[:,None]*omega**2*shaft
    fitted=np.cross(hub[:,::2],fit_force)-kq[:,None]*omega*np.abs(omega)*shaft
    # Legacy sessions have the solver inputs but no direct lift channel.
    blade_lift=(rows["lift_N"].to_numpy().reshape(-1,16) if "lift_N" in rows
                else scale*slope("cla"))
    rotor_lift=blade_lift[:,:2].sum(axis=1)
    speed=omega[:,0,0]
    ratio=np.divide(rotor_lift,speed**2,out=np.full(len(speed),np.nan),where=np.abs(speed)>=1.)
    return times[:,0], aero.sum(axis=1), fitted.sum(axis=1), ratio


def read_bin(path):
    clocks=[];estimated=[]
    reader=mavutil.mavlink_connection(str(path))
    try:
        while (msg:=reader.recv_match(type=["GZTM","HTRQ"])) is not None:
            if msg.get_type()=="GZTM":
                clocks.append((msg.TimeUS,msg.GzUS,msg.Run))
            else:
                estimated.append((msg.TimeUS,msg.TauX,-msg.TauY,-msg.TauZ))
    finally:
        reader.close()
    clock=np.array(clocks)
    if len(clock)<2 or np.any(clock[:,2]!=clock[0,2]) or np.any(np.diff(clock[:,:2],axis=0)<=0):
        raise ValueError("BIN needs monotonic GZTM anchors from one instrumented Tarot session.")
    est=np.array(estimated).reshape(-1,4)
    est[:,0]=np.interp(est[:,0],clock[:,0],clock[:,1],left=np.nan,right=np.nan)
    return str(int(clock[0,2])),est,clock[[0,-1],1]


def load(path):
    est=np.empty((0,4));bounds=None
    if path.suffix.lower()==".bin":
        run,est,bounds=read_bin(path)
        root=path.parent.parent
        body=root/"gz_logs"/(path.stem+".csv")
        if not body.exists():
            body=root/"gz_logs"/f"pending-{run}.csv"
    else:
        body=path;root=body.parent.parent
    with body.open() as f:
        marker=f.readline().strip()
    if not marker.startswith("# RLS_GZ_RUN="):
        raise ValueError("Select a numbered body CSV from gz_logs or a Tarot telemetry BIN.")
    actual=marker.split("=")[1]
    if bounds is not None and run!=actual:
        raise ValueError("BIN and CSV run IDs differ.")
    session=root/"sessions"/actual
    p=coefficients(session); blades=session/"blades.csv"
    with blades.open() as f:
        if f.readline().strip()!=marker:
            raise ValueError("Blade and body recording IDs differ.")
    results=[]
    for rows in pd.read_csv(blades,comment="#",chunksize=16*2048):
        if bounds is not None:
            rows=rows[rows.sim_us.between(*bounds)]
        if len(rows):
            results.append(reconstruct(rows,p))
    if not results:
        raise ValueError("No shared blade samples.")
    direct="lift_N" in rows.columns
    t,aero,fit,ratio=[np.concatenate(items) for items in zip(*results)]
    if np.any(np.diff(t)<=0):
        raise ValueError("Blade timestamps restarted.")
    parts=[]
    for chunk in pd.read_csv(body,comment="#",usecols=["sim_us","tau_x","tau_y","tau_z"],chunksize=100000):
        parts.append(chunk[chunk.sim_us.isin(t)])
    truth=pd.concat(parts).set_index("sim_us").reindex(t).to_numpy()
    good=np.isfinite(truth).all(axis=1)
    if not good.any():
        raise ValueError("No complete simultaneous blade and body samples.")
    t,truth=t[good],truth[good]
    return t,truth,fit[good],aero[good],est,lowpass(t,truth),ratio[good],p["fit"][0,0],direct


def lowpass(t,values):
    """Causal 5 Hz single-pole filter on the synchronized torque timeline."""
    filtered=values.copy()
    dt=np.diff(t)*1e-6
    typical=np.median(dt) if len(dt) else 0.
    for i,step in enumerate(dt,1):
        if step<=3*typical:
            weight=-np.expm1(-2*np.pi*5*step)
            filtered[i]=filtered[i-1]+weight*(values[i]-filtered[i-1])
    return filtered


def main():
    import tkinter as tk
    from tkinter import ttk,filedialog
    from concurrent.futures import ThreadPoolExecutor
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg,NavigationToolbar2Tk
    root=tk.Tk();root.title("Tarot rotor torque · body FRD")
    bar=ttk.Frame(root);bar.pack(fill="x")
    status=tk.StringVar(value="Open a telemetry BIN or numbered body CSV.")
    tabs=ttk.Notebook(root)
    tabs.pack(fill="both",expand=True)
    axis_names=("Roll (x)","Pitch (y)","Yaw (z)")
    axis=ttk.Combobox(bar,values=axis_names,state="readonly",width=11)
    axis.current(0)
    data=None
    pool=ThreadPoolExecutor(1)
    hidden=set()

    def make_page(name):
        panel=ttk.Frame(tabs)
        tabs.add(panel,text=name)
        fig=Figure(figsize=(10,7),constrained_layout=True)
        ax=fig.subplots()
        canvas=FigureCanvasTkAgg(fig,master=panel)
        NavigationToolbar2Tk(canvas,panel)
        canvas.get_tk_widget().pack(fill="both",expand=True)
        picks={}
        def pick(event):
            item=picks.get(event.artist)
            if item is None:
                return
            key,line,handle,text=item
            visible=not line.get_visible()
            if visible:
                hidden.discard(key)
            else:
                hidden.add(key)
            line.set_visible(visible)
            for artist in (handle,text):
                artist.set_alpha(1 if visible else .3)
            if ax.get_autoscaley_on() and any(l.get_visible() for l in ax.lines):
                ax.relim(visible_only=True)
                ax.autoscale_view(scalex=False)
            canvas.draw_idle()
        canvas.mpl_connect("pick_event",pick)
        return ax,canvas,picks

    torque_page=make_page("Body torque")
    blade_page=make_page("Rotor 0 · both blades")
    def render(page,title,ylabel,series):
        ax,canvas,picks=page
        ax.clear()
        picks.clear()
        ax.set(title=title,ylabel=ylabel,xlabel="Simulation time from first sample (s)")
        ax.grid(alpha=.25)
        for x,y,label,style in series:
            ax.plot(x,y,style,label=label)
        if series:
            legend=ax.legend()
            for line,handle,text in zip(ax.lines,legend.get_lines(),legend.get_texts()):
                key=(title,line.get_label())
                visible=key not in hidden
                line.set_visible(visible)
                for artist in (handle,text):
                    artist.set_picker(5)
                    artist.set_alpha(1 if visible else .3)
                    picks[artist]=(key,line,handle,text)
            ax.relim(visible_only=True)
            ax.autoscale_view()
        canvas.draw_idle()

    def draw(event=None):
        i=axis.current()
        series=[]
        if data is not None:
            t,truth,fit,aero,est,filtered,ratio,ref,direct=data
            time=(t-t[0])*1e-6
            for values,label,style in [(truth,"Applied rotor torque","-"),
                    (filtered,"Applied · 5 Hz low-pass",":"),(fit,"kf/kq · shaft speed","-"),
                    (aero,"LiftDrag reconstruction","--")]:
                series.append((time,values[:,i],label,style))
            if len(est):
                series.append(((est[:,0]-t[0])*1e-6,est[:,i+1],"CC4 · PWM (HTRQ)","-"))
        render(torque_page,axis_names[i],"Body FRD torque (N·m)",series)

    def draw_blade():
        series=[]
        if data is not None:
            t=data[0]
            ratio,ref,direct=data[-3:]
            time=(t-t[0])*1e-6
            label="Logged (L₀ + L₁) / ω²" if direct else "Reconstructed (L₀ + L₁) / ω² (legacy log)"
            series=[(time,ratio,label,"-"),(time,np.full(len(t),ref),"Static fit · whole rotor","--")]
        render(blade_page,"Rotor 0 · both blades","Lift coefficient kf [N/(rad/s)²]",series)

    axis.bind("<<ComboboxSelected>>",draw)
    tabs.bind("<<NotebookTabChanged>>",lambda _:axis.configure(
        state="readonly" if tabs.index("current")==0 else "disabled"))
    draw()
    draw_blade()
    def show(path):
        if not path:return
        button.state(["disabled"]);status.set("Reading "+Path(path).name)
        task=pool.submit(load,Path(path))
        def finish():
            if not task.done():
                root.after(100,finish);return
            button.state(["!disabled"])
            try:
                nonlocal data
                data=task.result()
                draw()
                draw_blade()
                status.set(f"{Path(path).name} · {len(data[0]):,} matched samples")
            except Exception as exc:
                status.set(str(exc))
        finish()
    def browse():
        show(filedialog.askopenfilename(initialdir=str(RUNS),filetypes=[("Tarot telemetry","*.BIN *.bin *.csv")]))
    button=ttk.Button(bar,text="Open recording",command=browse);button.pack(side="left")
    ttk.Label(bar,text="Axis").pack(side="left",padx=(12,3))
    axis.pack(side="left")
    ttk.Label(bar,textvariable=status).pack(side="left",padx=10)
    if len(sys.argv)>1:show(sys.argv[1])
    root.mainloop()

if __name__=="__main__":
    main()

