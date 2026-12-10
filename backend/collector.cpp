// 复用现场工程的序列号验证、会话与控制权申请。实机动作仅在 run 模式执行。
#include "site_config.hpp"
#include "robot_device.cpp"
#include "area_scan_3d_camera/Camera.h"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <vector>
using namespace mmind::eye;
namespace fs=std::filesystem;
using Pose=std::array<float,6>;
static void must(bool ok,std::string why){if(!ok)throw std::runtime_error(why);}
static void check(ErrorStatus s){must(s.isOK(),s.errorDescription);}
static void active(){must(!fs::exists("STOP"),"用户停止");}
static void delay(int ms){for(int i=0;i<ms;i+=30){active();std::this_thread::sleep_for(std::chrono::milliseconds(std::min(30,ms-i)));}}
static Pose readpose(RobotSession& s,bool joint){
    auto p=s.robot.GetCurrentPose(joint?ROBOT_SPACE_JOINT:ROBOT_SPACE_TASK);
    must(p!=nullptr,"控制器位姿读取失败");Pose v;std::copy_n(p->_fPosition,6,v.begin());
    for(float f:v)must(std::isfinite(f),"控制器返回无效坐标");return v;
}
// 任务空间比较四元数夹角，允许控制器返回不同但等价的 ZYZ 欧拉角。
static std::array<double,4> quat(Pose p){
    double k=acos(-1.)/360,a=p[3]*k,b=p[4]*k,c=p[5]*k;
    return {cos(b)*cos(a+c),-sin(b)*sin(a-c),sin(b)*cos(a-c),cos(b)*sin(a+c)};
}
static bool near(Pose a,Pose b,bool joint,float tolerance){
    for(int i=0;i<(joint?6:3);i++)if(fabs(a[i]-b[i])>tolerance)return false;
    if(joint)return true;
    auto u=quat(a),v=quat(b);double dot=0;for(int i=0;i<4;i++)dot+=u[i]*v[i];
    return fabs(dot)>cos(.3*acos(-1.)/360);
}
// 无损保存灰度。GUI 将任务图像转换成 PNG；预览使用原子发布的一帧邮箱。
static void gray(Frame2D frame,std::string name){
    auto im=frame.getGrayScaleImage();must(!im.isEmpty(),"空灰度图");
    std::ofstream out(name,std::ios::binary);out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<"P5\n"<<im.width()<<" "<<im.height()<<"\n255\n";
    out.write(reinterpret_cast<const char*>(im.data()),im.width()*im.height());out.close();
}
static void preview(Frame2D f){
    if(!fs::exists("preview.pgm")){gray(f,"preview.tmp");fs::rename("preview.tmp","preview.pgm");}
}
// 归档两套内参。深度以原始浮点毫米存储，GUI 转成 float32 TIFF。
static void intrinsics(Camera& cam){
    CameraIntrinsics in;check(cam.getCameraIntrinsics(in));std::ofstream f("camera_intrinsics.json");
    f.exceptions(std::ios::badbit|std::ios::failbit);f<<std::setprecision(15)<<"{";
    for(auto key:{"texture","depth"}){
        auto a=std::string(key)=="texture"?in.texture:in.depth;auto m=a.cameraMatrix;auto d=a.cameraDistortion;
        f<<"\""<<key<<"\":{\"fx\":"<<m.fx<<",\"fy\":"<<m.fy<<",\"cx\":"<<m.cx<<",\"cy\":"<<m.cy<<",\"distortion_k1_k2_p1_p2_k3\":["<<d.k1<<","<<d.k2<<","<<d.p1<<","<<d.p2<<","<<d.k3<<"]}";
        if(std::string(key)=="texture")f<<",";
    }f<<"}";f.close();
}
static long long now(){return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();}

// 从所选 IP 查询控制柜身份，界面不要求操作员记忆序列号。身份仍用于保护手眼外参。
static std::string identify(const char* ip){
    auto info=query_robot(ip);must(info.connected,info.error);
    must(info.serial==ROBOT1_SERIAL || info.serial==ROBOT2_SERIAL,"该控制柜不是已配置的现场 M1013");
    return info.serial;
}
// 遥测发往当前会话日志。运动时沿用执行运动的同一连接，避免第二个客户端争抢控制权。
static void telemetry(RobotSession& s){
    auto tcp=readpose(s,false),j=readpose(s,true);
    auto f=s.robot.get_current_tool_flange_posx();must(f!=nullptr,"法兰位姿读取失败");
    std::ostringstream line;line<<std::fixed<<std::setprecision(2)<<"POSE|"<<robot_state_name(s.robot.GetRobotState());
    for(auto a:{tcp,j}){line<<"|";for(float v:a)line<<v<<" ";}
    line<<"|";for(float v:f->_fPosition)line<<v<<" ";
    std::cout<<line.str()<<std::endl;
}
static int execute(int argc,char** argv){
 try{
    must(argc>=3,"启动参数缺失");Camera cam;
    if(std::string(argv[1])=="preview"){
        check(cam.connect(argv[2]));std::cout<<"预览相机已连接"<<std::endl;
        while(!fs::exists("STOP")){Frame2D frame;check(cam.capture2D(frame,15000));preview(frame);delay(120);}return 0;
    }
    must(argc==11 && std::string(argv[1])=="run","请从采集界面启动");
    bool joint=std::string(argv[5])=="J";float speed=std::stof(argv[6]);
    int settle=std::stoi(argv[7]),mask=std::stoi(argv[8]);std::string serial=identify(argv[3]),msg;
    // argv[4] 由界面传入：外参预设绑定的机械臂角色（robot1 / robot2），或 "any" 不校验。
    // 角色到序列号的映射只在 site_config.hpp 维护一份。
    std::string required=argv[4];
    if(required=="robot1")required=ROBOT1_SERIAL;
    else if(required=="robot2")required=ROBOT2_SERIAL;
    must(required=="any" || serial==required,"该外参只适用于 "+required+"，当前控制柜序列号 "+serial);
    must(speed>0 && speed<=30 && settle>=0 && settle<=60000,"速度或等待越界");
    must(serial==ROBOT1_SERIAL || serial==ROBOT2_SERIAL,"未知机械臂");
    auto& s=session_for_serial(serial);must(connect_and_validate(s,argv[3],serial,msg),msg);
    must(s.robot.GetCurrentTCP()==std::string(argv[9]),"现场激活 TCP 名称与填写值不符");
    must(s.robot.GetRobotState()==STATE_STANDBY,"请先在示教器使能并停稳");
    auto program=s.robot.GetProgramState();must(program!=DRL_PROGRAM_STATE_PLAY && program!=DRL_PROGRAM_STATE_HOLD,"已有控制器程序占用");
    if(mask){check(cam.connect(argv[2]));intrinsics(cam);}
    // 先完整解析并检查全部目标，首个节点与当前位置之间作为独立接近段处理。
    struct Segment{int photo;std::vector<Pose> points;};std::vector<Segment> plan;
    std::ifstream input("segments.txt");int n,id;Pose prev{};bool havePrev=false;
    auto branch=s.robot.get_current_solution_space();
    while(input>>n>>id){
        must(n>0 && n<=MAX_SPLINE_POINT,"样条点数越界");Segment seg{id,{}};
        for(int i=0;i<n;i++){
            Pose p;for(auto& x:p)must(bool(input>>x)&&std::isfinite(x),"路径数据损坏");
            Pose joints=p;
            if(!joint){auto ik=s.robot.ikin(p.data(),branch);must(ik!=nullptr,"逆解失败");std::copy_n(ik->_fPosition,6,joints.begin());}
            for(int k=0;k<6;k++)must(std::isfinite(joints[k]) && (!havePrev || fabs(joints[k]-prev[k])<60),"逆解或关节轨迹跳变，请检查起点、构型和采样密度");
            prev=joints;havePrev=true;seg.points.push_back(p);
        }plan.push_back(seg);
    }
    must(!plan.empty() && plan.front().points.size()==1,"示教路径缺少独立首点");
    bool autoStart=std::string(argv[10])=="approach";
    auto origin=readpose(s,joint),first=plan.front().points.front();
    bool approach=!near(origin,first,joint,.5);
    if(approach){
        must(autoStart,"当前位置与 CSV 首点不一致；可选择自动低速到首点");
        // 完整校验示教路径后才提示接近段。先展示当下的真实读数，再等现场确认。
        std::ostringstream prompt;
        prompt<<"APPROACH|"<<(joint?"关节 J1–J6 (°)":"基座 TCP XYZ(mm) / ZYZ(°)")<<"|";
        for(float x:origin)prompt<<x<<" ";prompt<<"|";for(float x:first)prompt<<x<<" ";
        std::cout<<prompt.str()<<std::endl;
        while(!fs::exists("APPROVE"))delay(100);
        active();must(near(readpose(s,joint),origin,joint,.35),"确认期间机械臂已移动，请重新执行");
    }
    must(ensure_authority(s,msg),msg);must(ensure_autonomous_mode(s,msg),msg);
    std::ofstream poses("robot_poses.csv");poses.exceptions(std::ios::failbit|std::ios::badbit);
    poses<<"id,before_ms,after_ms,x,y,z,a,b,c,j1,j2,j3,j4,j5,j6,flange_x,flange_y,flange_z,flange_a,flange_b,flange_c\n";
    for(size_t k=0;k<plan.size();k++){
        active();telemetry(s);while(fs::exists("PAUSE")){telemetry(s);delay(300);}
        auto& seg=plan[k];auto goal=seg.points.back();std::cout<<"段 "<<k+1<<"/"<<plan.size()<<std::endl;
        must(s.robot.GetRobotState()==STATE_STANDBY && s.access==1,"运动前状态异常");
        if((k || approach) && !(seg.points.size()==1 && near(readpose(s,joint),goal,joint,.025))){
            // 第零段只发送首点，速度独立限幅；成功后仍走统一的到位与静止检查。
            bool entry=(k==0);
            float rate=entry?std::min(speed,joint?3.f:10.f):speed;
            if(entry)std::cout<<"正在低速到示教首点"<<std::endl;
            float buf[MAX_SPLINE_POINT][6]{},vel[]={rate,entry?3.f:5.f},acc[]={2*rate,entry?6.f:10.f};
            int count=int(seg.points.size());for(int i=0;i<count;i++)std::copy_n(seg.points[i].begin(),6,buf[i]);
            // 指令接受与动作起动分别记录。没有开始执行的指令不能按已到位处理。
            const auto initial=readpose(s,joint);
            std::cout<<"运动目标 "<<(count==1?"单点":"样条")<<" 节点 "<<count<<" 终点 ";
            for(float value:goal)std::cout<<value<<" ";std::cout<<std::endl;
            bool ok=count==1?(joint?s.robot.MoveJAsync(buf[0],rate,2*rate):s.robot.MoveLAsync(buf[0],vel,acc)):
                              (joint?s.robot.amovesj(buf,count,speed,2*speed):s.robot.amovesx(buf,count,vel,acc));
            must(ok,"运动指令被拒绝");
            try{bool started=false;int stable=0;for(int tick=0;stable<4;tick++){
                delay(50);if(tick%6==0)telemetry(s);auto state=s.robot.GetRobotState();
                must(tick<12000 && s.access==1 && (state==STATE_MOVING || state==STATE_STANDBY),"运动故障或超时");
                auto actual=readpose(s,joint);
                started=started || state==STATE_MOVING || !near(actual,initial,joint,.04);
                if(tick>=100 && !started && !near(actual,goal,joint,.03))
                    throw std::runtime_error("第 "+std::to_string(k+1)+" 段已发送，控制器持续待机且未到目标；已停止任务");
                stable=state==STATE_STANDBY && s.robot.check_motion()==0 && near(actual,goal,joint,started?.15f:.03f)?stable+1:0;
            }}catch(...){s.robot.MoveStop(STOP_TYPE_QUICK);throw;}
        }
        if(!seg.photo)continue;
        delay(settle);auto before=readpose(s,true),tcp=readpose(s,false);
        must(near(joint?before:tcp,goal,joint,.5),"采集点偏差过大");
        auto flangePtr=s.robot.get_current_tool_flange_posx();must(flangePtr!=nullptr,"法兰不可用");
        Pose flange;std::copy_n(flangePtr->_fPosition,6,flange.begin());auto stamp=now();
        char tag[32];snprintf(tag,sizeof(tag),"%06d",seg.photo);std::string name=tag;
        // RGB/深度组合采集来自同一 SDK 帧；仅选灰度时跳过三维曝光。
        Frame2D img;Frame2DAnd3D frame;
        for(int attempt=0;;attempt++){
            active();must(near(readpose(s,true),before,true,.05),"重试前机械臂发生移动");
            auto status=mask&6?cam.capture2DAnd3D(frame,30000):cam.capture2D(img,15000);
            if(status.isOK())break;if(attempt==2)check(status);
        }
        if(mask&6)img=frame.frame2D();
        auto end=now();active();must(s.robot.GetRobotState()==STATE_STANDBY && near(readpose(s,true),before,true,.05),"曝光期间发生移动");
        if(mask&1)gray(img,"images/"+name+".pgm");preview(img);
        if(mask&4)check(frame.frame3D().saveUntexturedPointCloud(FileFormat::PLY,"pointcloud/"+name+".ply"));
        if(mask&2){auto depth=frame.frame3D().getDepthMap();must(!depth.isEmpty(),"深度为空");std::ofstream f("depth/"+name+".raw",std::ios::binary);
            f.exceptions(std::ios::failbit|std::ios::badbit);int dims[]={depth.width(),depth.height()};f.write((char*)dims,sizeof dims);
            f.write((char*)depth.data(),size_t(dims[0])*dims[1]*sizeof(float));f.close();}
        poses<<seg.photo<<","<<stamp<<","<<end<<std::setprecision(9);
        for(auto arr:{tcp,before,flange})for(float x:arr)poses<<","<<x;poses<<std::endl;
        std::cout<<"已保存 "<<name<<std::endl;
    }
    std::cout<<"任务完成"<<std::endl;return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}

// 监控与实机任务串行复用长连接，相机独立预览仍可同时运行。
int main(int argc,char** argv){
 if(argc!=3 || std::string(argv[1])!="monitor")return execute(argc,argv);
 try{
    auto home=fs::current_path();std::string ip=argv[2],serial=identify(argv[2]),msg;
    auto& s=session_for_serial(serial);must(connect_and_validate(s,ip,serial,msg),msg);
    while(!fs::exists("STOP")){
        telemetry(s);
        if(fs::remove("SERVO")){
            bool ok=enable_robot_servo(ip,serial,msg);
            std::cout<<(ok?"伺服已使能 ":"伺服未开启 ")<<msg<<std::endl;
        }
        if(fs::exists("RUN")){
            // 路径和各参数分别占一行，避免空格、中文目录及空 TCP 名称破坏解析。
            std::ifstream req("RUN");std::string path,line;std::getline(req,path);
            std::vector<std::string> args={"collector"};while(std::getline(req,line))args.push_back(line);
            req.close();fs::remove("RUN");must(args.size()==11 && args[3]==ip,"连接 IP 与任务不符");
            fs::current_path(fs::u8path(path));std::ofstream log("session.log",std::ios::app);
            auto out=std::cout.rdbuf(log.rdbuf()),err=std::cerr.rdbuf(log.rdbuf());
            std::vector<char*> av;for(auto& arg:args)av.push_back(arg.data());
            int code=execute(int(av.size()),av.data());
            std::cout.rdbuf(out);std::cerr.rdbuf(err);log.close();
            std::ofstream("done.tmp")<<code;fs::rename("done.tmp","done");fs::current_path(home);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}return 0;
}
