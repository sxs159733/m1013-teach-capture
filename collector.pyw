"""DB358999 示教轨迹工作站。Tk 负责交互，C++ 子进程持有相机和控制器连接。"""
import csv, json, os, shutil, subprocess, datetime, ipaddress
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import numpy as np
from PIL import Image,ImageTk
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from scipy.spatial.transform import Rotation
from planner import load, plan, segments, drl, trajectory_text
from settings import get as settings_get

ROOT=Path(__file__).resolve().parent
# 本机路径与现场默认值全部来自 settings.json / 环境变量，源码里不留绝对路径。
S=settings_get()
app=tk.Tk()
app.title("DB358999 · 示教轨迹视觉采集")
left=ttk.Frame(app,padding=8);left.pack(side="left",fill="y")
right=ttk.Frame(app,padding=8);right.pack(side="right",fill="both",expand=True)
fields={}
def field(label,default,choices=None):
    """按顺序排列参数；离线计划和实机运行均读取同一份表单快照。"""
    row=len(fields)
    ttk.Label(left,text=label).grid(row=row,column=0,sticky="w")
    value=tk.StringVar(value=default);fields[label]=value
    widget=ttk.Combobox(left,textvariable=value,values=choices,state="readonly",width=20) if choices else ttk.Entry(left,textvariable=value,width=23)
    widget.grid(row=row,column=1,sticky="ew")
    return value

filevar=field("示教 CSV","")
def browse():
    name=filedialog.askopenfilename(filetypes=[("示教数据","*.csv *.xlsx"),("全部文件","*")])
    if name:filevar.set(name)
ttk.Button(left,text="浏览",command=browse).grid(row=0,column=2)
ang=field("CSV 角度","deg",["deg","rad"])
length=field("CSV 长度","mm",["mm","m"])
unit=field("Time 单位","s",["s","ms"])
kind=field("规划模式","等次数",["等次数","等距离 mm","等时间 s","自定义百分比"])
value=field("次数 / 间隔 / 百分比列表","18")
weight=field("旋转权重 mm/rad","30")
mode=field("任务","自动采集",["自动采集","仅复现"])
speed=field("速度 °/s 或 mm/s","5")
settle=field("到位等待 s","0.5")
robot=field("控制柜 IP",S["default_robot1_ip"],S.robot_ip_choices())
# 常用地址预置在 settings.json，也允许输入更换后的控制柜地址。
robot_box=left.grid_slaves(row=len(fields)-1,column=1)[0]
robot_box.configure(state="normal")

cam=field("相机 IP",S["default_camera_ip"])
joint_mode=field("关节轨迹执行","逐点 MoveJ",["逐点 MoveJ","连续样条"])
start_mode=field("起点处理","自动低速到首点",["自动低速到首点","仅从首点启动"])
tool=field("示教时激活的 TCP 名称","")
# 仅在操作员确认仍使用同一台相机及相同安装时启用已有的眼在手上外参。
extrinsic=field("外参应用","关闭",["关闭"]+list(S.extrinsic_presets()))
def switches():
    box=ttk.Frame(left);box.grid(row=len(fields),columnspan=3)
    flags=[]
    for name,default in [("含端点",1),("灰度 PNG",1),("深度 TIFF",0),("点云 PLY",0)]:
        flag=tk.BooleanVar(value=default);flags.append(flag)
        ttk.Checkbutton(box,text=name,variable=flag).pack(side="left")
    return flags
ends,imageflag,depthflag,cloudflag=switches()
# 图和预览使用不同页签，采集时保留轨迹视图供操作员回看。
tabs=ttk.Notebook(right);tabs.pack(fill="both",expand=True)
traj=ttk.Frame(tabs);picture=ttk.Frame(tabs);tabs.add(traj,text="轨迹与拍照点");tabs.add(picture,text="相机灰度预览")
fig=Figure(figsize=(6,4));canvas=FigureCanvasTkAgg(fig,master=traj);canvas.get_tk_widget().pack(fill="both",expand=True)
viewer=ttk.Label(picture);viewer.pack(expand=True)
output=tk.Text(right,height=6,width=68);output.pack(fill="x")
def log(text):
    output.insert("end",str(text)+"\n");output.see("end")
proc=None
run=None
task=""
offset=0
def newdir(prefix):
    folder=ROOT/"采集与规划记录"/(prefix+"_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    folder.mkdir(parents=True);return folder

def dispatch(action):
    """每次执行重新解析参数，冻结本轮原始 CSV、拟合点、事件和 SDK 段边界。"""
    global run,pending
    if proc is not None and task=="preview" and action!="preview":
        # 等待相机真正释放后再执行新任务，避免两个 SDK 会话同时占用相机。
        pending=action
        stop_preview()
        return
    if proc is not None:
        messagebox.showinfo("设备正在使用","请先停止当前任务或预览，待连接释放后再启动。");return
    try:
        ip=str(ipaddress.IPv4Address(cam.get()))
        if action=="preview":
            run=newdir("实时预览");tabs.select(picture);launch(["preview",ip],"preview");return
        data=load(filevar.get(),ang.get(),length.get(),unit.get())
        w=float(weight.get());v=float(speed.get());dwell=float(settle.get())
        if not (0<v<=30 and 0<=dwell<=60 and 0<=w<=10000):raise ValueError("速度、等待或旋转权重越界")
        nodes,path,marks,xyz=plan(data,kind.get(),value.get(),ends.get(),w)
        joint=data[1] is not None
        pointwise=joint and joint_mode.get()=="逐点 MoveJ"
        if mode.get()=="仅复现":marks[:]=False
        cols=[f"j{i}" for i in range(1,7)] if joint else ["x","y","z","rx","ry","rz"]
        ax=fig.clear();ax=fig.add_subplot(111,projection="3d")
        shown=xyz if xyz is not None else path[:,:3]
        original=data[2] if xyz is not None else data[1][:,:3]
        ax.plot(*original.T,".",markersize=2,label="CSV");ax.plot(*shown.T,label="PCHIP")
        ax.scatter(*shown[marks].T,color="red",s=22,label="Capture");ax.legend()
        labels=["X (mm)","Y (mm)","Z (mm)"] if xyz is not None else ["J1 (deg)","J2 (deg)","J3 (deg)"]
        ax.set(xlabel=labels[0],ylabel=labels[1],zlabel=labels[2]);canvas.draw();tabs.select(traj)
        if action=="run" and mon is not None and (robot.get()!=bound_ip or not connected):
            raise ValueError("请先完成所选 IP 的连接，或断开已有机械臂连接")
        if action=="run" and not messagebox.askyesno("启动实机",f"{robot.get()} · {mode.get()} · {marks.sum()} 个拍照点\n请核对示教工具、起点、线缆及整个运动空间。立即执行？"):return
        run=newdir({"plan":"离线规划","drl":"DART仿真","run":"采集任务"}[action])
        mask=int(imageflag.get())+2*int(depthflag.get())+4*int(cloudflag.get())
        if mode.get()=="仅复现":mask=0
        elif not mask:raise ValueError("至少选择一种采集数据")
        config={k:x.get() for k,x in fields.items()}
        config.update(include_endpoints=ends.get(),output_mask=mask,space="joint" if joint else "TCP",capture_count=int(marks.sum()))
        (run/"config.json").write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding="utf8")
        # 归档统一为真正的 CSV，避免把工作簿二进制复制到 .csv 文件中。
        (run/"trajectory_raw.csv").write_text(trajectory_text(filevar.get()),encoding="utf-8-sig",newline="")
        table=np.column_stack([nodes,path])
        for name,rows in [("trajectory_fitted",table),("capture_points",table[marks])]:
            np.savetxt(run/(name+".csv"),rows,delimiter=",",header="parameter,"+",".join(cols),comments="",fmt="%.10g")
        with (run/"segments.txt").open("w") as fp:
            count=0
            for seg,photo in segments(path,marks,pointwise,joint):
                count+=int(photo);fp.write(f"{len(seg)} {count if photo else 0}\n")
                np.savetxt(fp,seg,fmt="%.9g")
        log(f"{len(path)} 个路径节点，{int(marks.sum())} 个拍照点。文件夹 {run}")
        if action=="drl":
            (run/"DB358999_simulation.drl").write_text(drl(path,marks,joint,v,dwell,pointwise),encoding="ascii");log("已生成 DB358999_simulation.drl")
        if action=="run":
            for sub in ("images","depth","pointcloud"):(run/sub).mkdir()
            # 外参预设绑定到机械臂角色，由后端用 site_config.hpp 的白名单校验身份。
            role=(S.extrinsic_presets().get(extrinsic.get()) or {}).get("arm_role","any") if extrinsic.get()!="关闭" else "any"
            launch(["run",ip,str(ipaddress.IPv4Address(robot.get())),role,"J" if joint else "X",str(v),str(round(dwell*1000)),str(mask),tool.get(),"approach" if start_mode.get()=="自动低速到首点" else "strict"],"run")
    except Exception as exc:messagebox.showerror("操作失败",str(exc))

def launch(args,job):
    """任务目录通过工作目录传给 SDK；所有相对路径都落在同一轮记录下。"""
    global proc,task,offset
    if job=="run" and mon is not None:
        # 先建立日志再发布 RUN。界面首轮轮询可立即读空文件，后台随后以追加模式记录。
        # 任务目录每轮独立；使用独占创建，防止误用旧日志或覆盖已有记录。
        (run/"session.log").touch(exist_ok=False)
        request=mon_dir/"RUN.tmp"
        request.write_text("\n".join([str(run),*args])+"\n",encoding="utf8")
        request.replace(mon_dir/"RUN")
        proc=SessionJob(run,mon)
    else:
        proc=spawn(args,run)
    if job=="preview":
        preview_state.set("正在预览")
        preview_stop.configure(state="normal")
    task=job;offset=0;poll()

def finalize():
    """仅转换已确认的采集编号，保存原始浮点深度；失败时保留中间文件。"""
    poses=run/"robot_poses.csv"
    if not poses.exists():return 0
    rows=list(csv.DictReader(poses.open(encoding="ascii")))
    for row in rows:
        tag=f"{int(row['id']):06d}"
        pgm=run/"images"/(tag+".pgm");raw=run/"depth"/(tag+".raw")
        if pgm.exists():
            with Image.open(pgm) as im:im.save(pgm.with_suffix(".png"))
            pgm.unlink()
        if raw.exists():
            with raw.open("rb") as f:
                w,h=np.fromfile(f,dtype="<i4",count=2)
                Image.fromarray(np.fromfile(f,dtype="<f4").reshape(h,w)).save(raw.with_suffix(".tiff"))
            raw.unlink()
    # 基座系法兰乘以相机至法兰外参。预设值来自 settings.json 的 extrinsic_presets。
    cfg=json.loads((run/"config.json").read_text(encoding="utf8"))
    preset=S.extrinsic_presets().get(cfg.get("外参应用"))
    if rows and preset:
        hand=Rotation.from_quat(preset["quaternion_xyzw"])
        offset=np.asarray(preset["translation_mm"],dtype=float)
        with (run/"camera_poses.csv").open("w",newline="") as stream:
            writer=csv.writer(stream);writer.writerow(["id","x_mm","y_mm","z_mm","qw","qx","qy","qz"])
            for row in rows:
                flange=np.array([float(row["flange_"+k]) for k in "xyzabc"])
                rot=Rotation.from_euler("ZYZ",flange[3:],degrees=True)
                center=flange[:3]+rot.apply(offset)
                x,y,z,w=(rot*hand).as_quat()
                writer.writerow([row["id"],*center,w,x,y,z])
    return len(rows)

def poll():
    """界面轮询原子发布的灰度帧。实时预览和任务采集由同一个相机会话负责。"""
    global proc,offset,pending
    code=proc.poll()
    with (run/"session.log").open("rb") as f:
        f.seek(offset)
        for raw in f:
            if not raw.endswith(b"\n") and code is None:break
            offset+=len(raw);display_line(raw.decode("utf8","replace").rstrip())
    frame=run/"preview.pgm"
    if frame.exists():
        with Image.open(frame) as im:
            im.thumbnail((720,490));viewer.photo=ImageTk.PhotoImage(im)
        viewer.configure(image=viewer.photo);frame.unlink()
    if code is None:app.after(120,poll);return
    proc=None
    if task=="preview":
        preview_state.set("预览已停止")
        preview_stop.configure(state="disabled")
        next_action,pending=pending,None
        if next_action:app.after_idle(lambda:dispatch(next_action))
    if task=="run" and mon is None:pose_text.set("任务连接已关闭")
    if task=="run":
        try:
            n=finalize()
            report={"status":"stopped" if (run/"STOP").exists() else ("complete" if code==0 else "failed"),"saved_samples":n,"exit_code":code}
            (run/"report.json").write_text(json.dumps(report,indent=2));log(report)
        except Exception as exc:log("数据整理失败，原始数据保留："+str(exc))
def stop():
    """停止标志由运动等待循环检查，曝光中的停止在 SDK 返回后处理。"""
    if proc is not None:(run/"STOP").touch()
def pause():
    """暂停发生在样条段边界；再次点击继续同一任务。"""
    if proc is not None and task=="run":
        flag=run/"PAUSE"
        if flag.exists():flag.unlink();log("继续")
        else:flag.touch();log("将在当前段结束后暂停")
# 连接状态独立于相机预览；实机任务使用监控会话，确保手动使能后控制权连续。
mon=None
connected=False
pending=None
bound_ip=""
mon_pos=0
pose_text=tk.StringVar(value="机械臂未连接")
preview_state=tk.StringVar(value="预览未启动")
def spawn(args,folder):
    """SDK 的 dll 目录必须进 PATH，后端才能找到 MechEyeApi.dll 及其依赖。"""
    env=os.environ.copy()
    dirs=[str(S.dll_dir())]+[str(p) for p in (S["extra_path"] or [])]
    env["PATH"]=";".join(d for d in dirs+[env.get("PATH","")] if d)
    exe=S.collector_exe()
    with (folder/"session.log").open("wb") as f:
        return subprocess.Popen([str(exe),*args],cwd=folder,env=env,stdout=f,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)

class SessionJob:
    """将长连接任务的完成文件转换为普通子进程的轮询语义。"""
    def __init__(self,folder,worker):
        self.folder,self.worker=folder,worker
    def poll(self):
        done=self.folder/"done"
        if done.exists():return int(done.read_text())
        return self.worker.poll()

def display_line(line):
    """以控制器的实际读数刷新三个坐标行，不在滚动日志里堆积遥测。"""
    if line.startswith("APPROACH|"):
        # 后端等待同一任务目录内的授权文件，关闭对话框或停止都不会触发运动。
        _,label,current,goal=line.split("|")
        text=(f"{label}\n当前位置　{current}\nCSV 首点　{goal}\n\n"
              "确认整个接近路径有足够空间后，点击「是」低速到首点并继续本轮任务。")
        if not (run/"STOP").exists() and messagebox.askyesno("确认自动到首点",text):
            (run/"APPROVE").touch()
        else:
            (run/"STOP").touch()
        return
    if not line.startswith("POSE|"):
        log(line)
        return
    _,state,tcp,joints,flange=line.split("|")
    pose_text.set(f"{bound_ip if mon else robot.get()}   {state}   {datetime.datetime.now():%H:%M:%S}\n"
                  f"基座 TCP   XYZ(mm) / ZYZ(°)   {tcp}\n基座法兰   XYZ(mm) / ZYZ(°)   {flange}\n关节 J1–J6 (°)   {joints}")

def watch():
    global mon,mon_pos,connected
    code=mon.poll()
    with (mon_dir/"session.log").open("rb") as f:
        f.seek(mon_pos)
        for line in f:
            if not line.endswith(b"\n") and code is None:break
            mon_pos+=len(line)
            text=line.decode("utf8","replace").strip()
            if text.startswith("POSE|"):connected=True
            display_line(text)
    if code is None:
        servo.configure(state="normal" if connected and not (proc and task=="run") and not (mon_dir/"STOP").exists() else "disabled")
        app.after(200,watch)
    else:
        mon=None;connected=False
        servo.configure(state="disabled");robot_box.configure(state="normal")
        link.configure(text="连接机械臂");pose_text.set("机械臂已断开")

def toggle_robot():
    global mon,bound_ip,mon_dir,mon_pos
    if proc and task=="run":return
    if mon is not None:
        (mon_dir/"STOP").touch()
        return
    try:
        bound_ip=str(ipaddress.IPv4Address(robot.get()))
        mon_dir=newdir("机械臂连接");mon_pos=0;mon=spawn(["monitor",bound_ip],mon_dir)
        robot_box.configure(state="disabled");link.configure(text="断开机械臂")
        pose_text.set("正在连接 "+bound_ip);watch()
    except (ValueError,OSError) as exc:messagebox.showerror("连接失败",str(exc))

def enable_servo():
    """仅对当前已连接且空闲的控制器发送手动使能请求。"""
    if connected and mon is not None and not (proc and task=="run"):
        (mon_dir/"SERVO").touch()
        log("已请求打开伺服 · "+bound_ip)

def stop_preview():
    if proc and task=="preview":
        preview_state.set("正在停止预览，等待相机释放…")
        preview_stop.configure(state="disabled")
        stop()

# 把停止按钮放在预览页最上方；即使图像尚未到达也可点击。
toolbar=ttk.Frame(picture);toolbar.pack(side="top",before=viewer,fill="x")
preview_stop=ttk.Button(toolbar,text="停止预览",command=stop_preview,state="disabled")
preview_stop.pack(side="left",padx=8,pady=5)
ttk.Label(toolbar,textvariable=preview_state).pack(side="left")
panel=ttk.LabelFrame(right,text="机械臂实时位姿");panel.pack(before=tabs,fill="x")
link=ttk.Button(panel,text="连接机械臂",command=toggle_robot);link.grid(row=0,column=0)
servo=ttk.Button(panel,text="打开伺服",state="disabled",command=enable_servo);servo.grid(row=0,column=1)
ttk.Label(panel,textvariable=pose_text,justify="left").grid(row=1,columnspan=2,sticky="w")
def close():
    """关闭窗口前释放相机和控制柜连接，等待进行中的任务停止。"""
    global pending
    pending=None
    if proc:stop()
    if mon:(mon_dir/"STOP").touch()
    if proc or mon:app.after(250,close)
    else:app.destroy()
bar=ttk.Frame(left);bar.grid(row=len(fields)+1,columnspan=3)
for i,(name,fn) in enumerate([("离线规划",lambda:dispatch("plan")),("生成 DRL",lambda:dispatch("drl")),("实时预览",lambda:dispatch("preview")),("实机执行",lambda:dispatch("run")),("段间暂停 / 恢复",pause),("停止",stop)]):
    ttk.Button(bar,text=name,command=fn).grid(row=i//2,column=i%2,sticky="ew",pady=3)
app.protocol("WM_DELETE_WINDOW",close)
# settings.json 读失败时提示一次，不影响继续使用内置默认值。
if S.error:app.after(200,lambda:messagebox.showwarning("配置提示",S.error))
app.mainloop()
