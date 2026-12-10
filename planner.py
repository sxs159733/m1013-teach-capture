"""示教 CSV 解析、插值和采集事件规划。所有运动与 DRL 导出使用同一段列表。"""
import csv
import io
import re
import warnings
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation, Slerp

def trajectory_text(path):
    """按文件内容识别文本 CSV 或 Excel 工作簿，兼容扩展名误写为 .csv 的文件。"""
    raw=Path(path).read_bytes()
    if raw.startswith(b"PK\x03\x04"):
        from openpyxl import load_workbook
        from zipfile import ZipFile
        with ZipFile(io.BytesIO(raw)) as archive:
            if "xl/workbook.xml" not in archive.namelist():
                raise ValueError("文件是压缩包，未找到 Excel 工作簿")
        # 用二进制流绕过扩展名判断。读取活动工作表的缓存值，不执行宏或公式。
        book=load_workbook(io.BytesIO(raw),read_only=True,data_only=True)
        try:
            output=io.StringIO()
            writer=csv.writer(output)
            for row in book.active.iter_rows(values_only=True):
                if any(value is not None and value!="" for value in row):
                    writer.writerow(row)
            return output.getvalue()
        finally:
            book.close()
    try:return raw.decode("utf-8-sig")
    except UnicodeDecodeError:return raw.decode("gb18030")

def load(path, angle, length, timeunit):
    """先统一为 CSV 文本，再沿用同一套表头映射、位姿和时间校验。"""
    text=trajectory_text(path)
    reader=csv.DictReader(io.StringIO(text),dialect=csv.Sniffer().sniff(text[:4096],delimiters=",;\t"))
    names={re.sub(r'\s*[\(\[].*|_(?:deg|rad|mm|m|s|ms)$','',k.strip().lower()):k for k in reader.fieldnames}
    # 监控日志同时导出实际、目标、绝对编码器和误差列，只映射实际关节角及当前工具位姿。
    # 按完整表头辨认这类监控文件，避免通用 CSV 中同名但单位不同的列被误判。
    monitor_axes=[f"pos_j{i}[deg]" for i in range(1,7)]
    monitor_tcp=[f"tool_pos_{axis}[mm,deg]" for axis in ("x","y","z","rx","ry","rz")]
    if all(k in reader.fieldnames for k in monitor_axes+monitor_tcp):
        for i,key in enumerate(monitor_axes,1):
            names[f"j{i}"]=key
        for axis,key in zip(("x","y","z","rx","ry","rz"),monitor_tcp):
            names[axis]=key
        # 设备时钟以秒计，减去首帧得到相对时间；缺少设备时钟时使用主机 Unix 时间。
        for clock in ("device_time","unix_time"):
            if clock in names:
                names["time"]=names[clock]
                break
        angle,length,timeunit="deg","mm","s"
    rows=list(reader)
    def columns(keys):
        if not all(k in names for k in keys): return None
        a=np.array([[float(r[names[k]]) for k in keys] for r in rows])
        if not np.isfinite(a).all(): raise ValueError("列中存在非有限值")
        return a
    j=columns([f"j{i}" for i in range(1,7)])
    xyz=columns(list("xyz"))
    rot=columns(["rx","ry","rz"])
    if rot is None: rot=columns(list("abc"))
    if len(rows)<2 or (j is None and (xyz is None or rot is None)): raise ValueError("至少两行 J1…J6 或 X Y Z Rx Ry Rz")
    scale=180/np.pi if angle=="rad" else 1
    j=None if j is None else j*scale
    xyz=None if xyz is None else xyz*(1000 if length=="m" else 1)
    rot=None if rot is None else Rotation.from_euler("ZYZ",rot*scale,degrees=True)
    t=columns(["time"])
    timed=t is not None
    t=t.ravel()*(.001 if timeunit=="ms" else 1) if timed else np.arange(len(rows),dtype=float)
    if min(np.diff(t))<=0: raise ValueError("Time 必须严格递增")
    return t-t[0],j,xyz,rot,timed

def plan(data,mode,param,endpoints,weight):
    """使用 PCHIP 保留示教节点。旋转使用四元数球面插值；加权弧长处理原地旋转。"""
    t,j,xyz,rot,timed=data
    if len(t)>100000: raise ValueError("示教记录超过十万行")
    grid=np.sort(np.r_[t,(t[:-1]+t[1:])/2])
    joint=PchipInterpolator(t,j) if j is not None else None
    pos=PchipInterpolator(t,xyz) if xyz is not None else None
    ori=Slerp(t,rot) if rot is not None else None
    delta=np.linalg.norm(np.diff(pos(grid),axis=0),axis=1) if pos else np.zeros(len(grid)-1)
    if ori:
        r=ori(grid); turns=(r[:-1].inv()*r[1:]).magnitude()
    else: turns=np.linalg.norm(np.diff(joint(grid),axis=0),axis=1)*np.pi/180
    # 纯关节 CSV 使用关节空间参数；毫米等距模式要求实测 TCP 位置。
    metric=delta if mode=="等距离 mm" else delta+weight*turns
    s=np.r_[0,np.cumsum(metric)]
    def inverse(values):
        support=np.r_[True,np.diff(s)>1e-10]
        if s[-1]<=1e-10: raise ValueError("路径长度为零，请使用时间或自定义模式")
        return np.interp(values,s[support],grid[support])
    if mode=="自定义百分比":
        marks=np.array([float(x) for x in re.split(r'[,， ]+',param.strip())])*t[-1]/100
    elif mode=="等次数":
        n=int(param)
        if not 1<=n<=5000: raise ValueError("次数范围 1–5000")
        fractions=np.linspace(0,1,n) if endpoints and n>1 else (np.arange(n)+.5)/n
        marks=inverse(fractions*s[-1])
        if endpoints and n>1: marks[-1]=t[-1]
    else:
        bytime=mode=="等时间 s"
        if bytime and not timed: raise ValueError("等时间规划需要 Time 列")
        if not bytime and xyz is None: raise ValueError("等距离规划需要 XYZ 列")
        total=t[-1] if bytime else s[-1]; step=float(param)
        if not np.isfinite(step) or step<=0 or total/step>5000: raise ValueError("间隔无效或点数过多")
        v=np.arange(0 if endpoints else step/2,total,step)
        marks=v if bytime else inverse(v)
        if endpoints: marks=np.r_[marks,t[-1]]
    if not len(marks) or not np.isfinite(marks).all() or min(marks)<0 or max(marks)>t[-1] or np.any(np.diff(marks)<=0): raise ValueError("拍照位置必须严格递增且在轨迹内")
    nodes=np.unique(np.r_[grid,marks]); selected=np.isin(nodes,marks)
    if joint: path=joint(nodes)
    else:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            path=np.c_[pos(nodes),ori(nodes).as_euler("ZYZ",degrees=True)]
    return nodes,path,selected,pos(nodes) if pos else None

def joint_steps(path,marks):
    """按关节折线逼近密集示教点。在每个拍照点切段，误差限 0.05°（各轴），并限制单步跨度。"""
    yield path[:1],bool(marks[0])
    previous=path[0].copy()
    start=0
    for end in np.unique(np.r_[np.flatnonzero(marks),len(path)-1]):
        if end<=start:continue
        # 用显式栈拆分偏离直线的子段。沿线投影必须单调，保留回退和折返点。
        stack=[(start,int(end))]
        while stack:
            left,right=stack.pop()
            block=path[left:right+1];direction=block[-1]-block[0]
            if len(block)>2:
                norm=float(direction@direction)
                fraction=np.clip((block-block[0])@direction/norm,0,1) if norm else np.zeros(len(block))
                deviation=np.max(np.abs(block-block[0]-fraction[:,None]*direction),axis=1)
                split=int(np.argmax(deviation))
                if deviation[split]<=.05:
                    reverse=np.flatnonzero(np.diff(fraction)<-1e-6)
                    split=int(reverse[0]+1) if len(reverse) else ((right-left)//2 if max(abs(direction))>5 else 0)
                if 0<split<right-left:
                    stack.extend([(left+split,right),(left,left+split)])
                    continue
            # 忽略相对上一实际下发目标的微小抖动，拍照边界和终点始终保留。
            if max(abs(path[right]-previous))>.05 or marks[right] or right==len(path)-1:
                previous=path[right].copy()
                yield path[right:right+1],bool(marks[right])
        start=int(end)

def segments(path,marks,pointwise=False,joint=False):
    """每个采集点和控制器样条点数上限都会结束当前段，保留全部内部节点。"""
    if pointwise:
        yield from joint_steps(path,marks)
        return
    yield path[:1],bool(marks[0])
    first=1
    for i in range(1,len(path)):
        if marks[i] or i-first+1==100 or i==len(path)-1:
            block=path[first-1:i+1]
            # 带入上一段终点检查点间距离。密集抖动或满容量的关节样条在现场
            # 曾被控制器接收却没有起动；发送前就将这一段转为简化的逐点运动。
            # 不对已提交的运动进行自动重发，避免控制器延迟启动时出现叠加命令。
            dense=joint and len(block)>2 and (
                len(block)-1>=100 or np.any(np.max(np.abs(np.diff(block,axis=0)),axis=1)<.01))
            if dense:
                flags=np.zeros(len(block),dtype=bool)
                flags[-1]=marks[i]
                steps=joint_steps(block,flags)
                next(steps)  # 上一段终点已执行，避免重复下发或重复拍照。
                yield from steps
            else:
                yield path[first:i+1],bool(marks[i])
            first=i+1

def drl(path,marks,joint,speed,settle,pointwise=False):
    """仿真使用相同的段边界、速度和等待，注释标识外部相机触发位置。"""
    lines=["# DB358999 - DART Studio simulation; poses use base coordinates.", "# Set the same active TCP as during teaching before running."]
    for i,(seg,photo) in enumerate(segments(path,marks,pointwise,joint)):
        values=[("posj" if joint else "posx")+"("+", ".join(f"{v:.7f}" for v in p)+")" for p in seg]
        fn=("movej" if joint else "movel") if len(seg)==1 else ("movesj" if joint else "movesx")
        arg=values[0] if len(seg)==1 else "[\n    "+",\n    ".join(values)+"\n]"
        vel=str(speed) if joint else f"[{speed}, 5]"
        acc=str(2*speed) if joint else f"[{2*speed}, 10]"
        # 仿真首段使用和实机一致的接近速度上限；仿真起始关节应与现场一致。
        if i==0:
            rate=min(speed,3 if joint else 10)
            vel=str(rate) if joint else f"[{rate}, 3]"
            acc=str(2*rate) if joint else f"[{2*rate}, 6]"
        lines.append(f"{fn}({arg}, vel={vel}, acc={acc})")
        if photo: lines.extend([f"# Capture at segment {i}: simulation dwell only",f"wait({settle})"])
    return "\n".join(lines)+"\n"

