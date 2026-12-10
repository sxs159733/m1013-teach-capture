#include "site_config.hpp"
#include "hardware_config.hpp"
#include "robot_device.hpp"
// DRFLEx.h 在 CDRFL 之上提供安全状态回调：安全功能（SOS/STO）触发导致控制器自行
// 切断伺服时，可以把具体的安全状态写进日志，便于区分“程序停止”和“安全停机”。
#include "vendor/doosan/DRFLEx.h"
#include "hold_to_run.hpp"
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <cmath>
#include <algorithm>
#include <array>
#include <fstream>
#include <filesystem>

namespace {
// 每台机械臂拥有独立的长连接。CDRFL 对象必须持续存在：若命令后立即析构并断开，
// 控制器会释放本程序的控制权，伺服可能随即回到 SAFE_OFF，法兰输出也可能不生效。
struct RobotSession {
    DRAFramework::CDRFLEx robot;
    std::mutex mutex;
    std::mutex monitor_mutex;
    std::atomic<int> access{0}; // 0=未知/等待，1=已授予，-1=拒绝或丢失。
    std::array<float,6> latest_joint_torque{};
    std::array<float,6> latest_joint_angles{};
    bool torque_available=false;
    std::chrono::steady_clock::time_point torque_updated{}; // 与力矩数组一起受 monitor_mutex 保护。
    bool connected=false;
    std::string ip;
    std::string expected_serial;
    std::string model,controller_version; // 最近一次经身份验证的控制器信息。
    // 控制器安全功能状态。SAFETY_STATE / 停止类型只用于诊断，不参与运动决策。
    std::atomic<int> safety_state{-1};
    std::atomic<int> safety_stop_type{-1};
};

RobotSession g_robot1;
RobotSession g_robot2;
// 停止锁存跨越所有运动段和到位等待；停止后禁止继续下降或接通夹爪。
// 两台机械臂共用同一个标志：任一台收到停止都意味着本次抓取计划不能再自动继续。
std::atomic<bool> grasp_cancelled{false};

// 控制器状态码转成可读名称，避免日志里只出现 "state=10" 这种难以判断的数字。
const char* robot_state_name(int state) {
    switch(state) {
        case STATE_INITIALIZING: return "INITIALIZING";
        case STATE_STANDBY: return "STANDBY";
        case STATE_MOVING: return "MOVING";
        case STATE_SAFE_OFF: return "SAFE_OFF";
        case STATE_TEACHING: return "TEACHING";
        case STATE_SAFE_STOP: return "SAFE_STOP";
        case STATE_EMERGENCY_STOP: return "EMERGENCY_STOP";
        case STATE_HOMMING: return "HOMMING";
        case STATE_RECOVERY: return "RECOVERY";
        case STATE_SAFE_STOP2: return "SAFE_STOP2";
        case STATE_SAFE_OFF2: return "SAFE_OFF2";
        case STATE_NOT_READY: return "NOT_READY";
        default: return "UNKNOWN";
    }
}

// 安全控制器功能状态。SOS / STO 触发时控制器会自行切断伺服，程序无法阻止。
const char* safety_state_name(int state) {
    switch(state) {
        case SAFETY_STATE_BP_START: return "boot-start";
        case SAFETY_STATE_BP_INIT: return "boot-init";
        case SAFETY_STATE_VD_STO: return "violation-detected STO";
        case SAFETY_STATE_VD_SOS: return "violation-detected SOS";
        case SAFETY_STATE_JH_SOS: return "jog-homing SOS";
        case SAFETY_STATE_JH_MOVE: return "jog-homing MOVE";
        case SAFETY_STATE_HG_MOVE: return "hand-guiding MOVE";
        case SAFETY_STATE_RV_SOS: return "recovery SOS";
        case SAFETY_STATE_RV_MOVE: return "recovery MOVE";
        case SAFETY_STATE_RV_BACK: return "recovery BackDrive";
        case SAFETY_STATE_RV_HG_MOVE: return "recovery hand-guiding MOVE";
        case SAFETY_STATE_SW_SOS: return "standalone-workspace SOS";
        case SAFETY_STATE_SW_RUN: return "standalone-workspace RUN";
        case SAFETY_STATE_CW_SOS: return "collaborative-workspace SOS";
        case SAFETY_STATE_CW_RUN: return "collaborative-workspace RUN";
        case SAFETY_STATE_CM_RUN: return "collision-mute RUN";
        case SAFETY_STATE_AM_RUN: return "auto-measure RUN";
        case SAFETY_STATE_DRL_JH_SOS: return "DRL jog-homing SOS";
        case SAFETY_STATE_DRL_HG_MOVE: return "DRL hand-guiding MOVE";
        default: return "unknown";
    }
}

// 分段抓取的执行计划。保存下来是为了“立即停止”之后能从停住的那一段继续，而不是
// 从头重跑：重跑会以当前 TCP 重新计算抬升 100 mm，路径和姿态都会变。
// 计划连同机械臂身份一起保存：续跑必须回到原来那台机械臂，不能换成下拉框里的另一台。
struct GraspPlan {
    bool valid=false;
    int arm_index=0;                              // 1 = 机械臂 1，2 = 机械臂 2
    std::string serial;                           // 与 arm_index 对应的控制器序列号
    std::string ip;
    int output_port=0;
    double speed=0, acceleration=0;
    std::array<float,6> start{};                  // 起动时锁定的起始位姿/姿态
    std::array<std::array<float,6>,3> path{};     // 抬升 → 平移 → 下降
    int stage=0;                                  // 0..2 = 三段运动，3 = 停顿并接通夹爪
};
GraspPlan g_grasp_plan;

// 机械臂编号与控制器身份的对应关系集中在这里，避免各入口各写一份序列号。
const char* robot_serial_for_arm(int arm_index) {
    return arm_index==1 ? ROBOT1_SERIAL : ROBOT2_SERIAL;
}
int arm_for_serial(const std::string& serial) {
    return serial==robot_serial_for_arm(1) ? 1 : serial==robot_serial_for_arm(2) ? 2 : 0;
}

// 逐行落盘保存运动诊断；即使界面日志被关闭，也能追溯停机前的状态和控制器报警。
// 只读取状态，不清除保护、不绕过控制器安全停机。
void motion_diagnostic(RobotSession& session,const std::string& event) {
    const auto path=std::filesystem::temp_directory_path()/"VisualGrip-motion.log";
    std::ofstream file(path,std::ios::app);
    const auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    const int state=static_cast<int>(session.robot.GetRobotState());
    const int safety=session.safety_state.load();
    file<<ms<<" "<<event<<" state="<<state<<"("<<robot_state_name(state)<<")"
        <<" mode="<<static_cast<int>(session.robot.GetRobotMode())
        <<" access="<<session.access.load()
        <<" safety="<<safety<<"("<<safety_state_name(safety)<<")"
        <<" safety_stop_type="<<session.safety_stop_type.load();
    if(const auto pose=session.robot.GetCurrentPose(ROBOT_SPACE_TASK)) {
        file<<" tcp=["<<pose->_fPosition[0]<<","<<pose->_fPosition[1]<<","<<pose->_fPosition[2]
            <<","<<pose->_fPosition[3]<<","<<pose->_fPosition[4]<<","<<pose->_fPosition[5]<<"]";
    }
    if(const auto joints=session.robot.GetCurrentPose(ROBOT_SPACE_JOINT)) {
        file<<" joints=[";
        for(int i=0;i<6;++i) file<<(i?",":"")<<joints->_fPosition[i];
        file<<"]";
    }
    if(const auto alarm=session.robot.GetLastAlarm())
        file<<" last_alarm="<<alarm->_iIndex<<" group="<<static_cast<int>(alarm->_iGroup)
            <<" level="<<static_cast<int>(alarm->_iLevel);
    file<<std::endl;
}

void update_safety_state(RobotSession& session,int state) {
    // 此函数运行在 DRFL 的监控回调线程中。回调期间 SDK 可能仍持有内部锁，
    // 因此这里只保存状态，绝不能从这里调用 GetRobotState/GetCurrentPose 等 SDK 接口。
    // 后续运动诊断在普通调用线程写日志时，会读取下面缓存的安全状态。
    session.safety_state.store(state);
}
void on_robot1_safety(const SAFETY_STATE state) { update_safety_state(g_robot1,static_cast<int>(state)); }
void on_robot2_safety(const SAFETY_STATE state) { update_safety_state(g_robot2,static_cast<int>(state)); }

void update_safety_stop_type(RobotSession& session,int type) {
    // 与安全状态回调相同，只缓存回调值，避免在 SDK 回调里再次进入 SDK。
    session.safety_stop_type.store(type);
}
void on_robot1_safety_stop(const unsigned char type) { update_safety_stop_type(g_robot1,static_cast<int>(type)); }
void on_robot2_safety_stop(const unsigned char type) { update_safety_stop_type(g_robot2,static_cast<int>(type)); }

std::string controller_diagnostic(RobotSession& session) {
    const int state=static_cast<int>(session.robot.GetRobotState());
    const int safety=session.safety_state.load();
    std::string result=" state="+std::to_string(state)+"("+robot_state_name(state)+
        ") access="+std::to_string(session.access.load())+
        " safety="+std::to_string(safety)+"("+safety_state_name(safety)+")";
    if(const auto alarm=session.robot.GetLastAlarm()) result+=" last_alarm="+std::to_string(alarm->_iIndex);
    return result;
}

// 斗山默认姿态为 Z-Y-Z 欧拉角。比较旋转矩阵而非逐项角度差，避免 0/360 度
// 或欧拉角奇异点的等价表示导致误停。返回两个实际空间朝向之间的夹角（度）。
double orientation_error(const float* actual,const float* expected) {
    auto rotation=[](const float* p) {
        const double k=3.14159265358979323846/180.0;
        const double a=p[3]*k,b=p[4]*k,c=p[5]*k;
        const double ca=std::cos(a),sa=std::sin(a),cb=std::cos(b),sb=std::sin(b),cc=std::cos(c),sc=std::sin(c);
        return std::array<double,9>{ca*cb*cc-sa*sc,-ca*cb*sc-sa*cc,ca*sb,
            sa*cb*cc+ca*sc,-sa*cb*sc+ca*cc,sa*sb,-sb*cc,sb*sc,cb};
    };
    const auto a=rotation(actual),b=rotation(expected);
    double trace=0;
    for(size_t i=0;i<a.size();++i) trace+=a[i]*b[i];
    return std::acos(std::clamp((trace-1.0)/2.0,-1.0,1.0))*180.0/3.14159265358979323846;
}

void update_access(RobotSession& session,MONITORING_ACCESS_CONTROL state) {
    if (state==MONITORING_ACCESS_CONTROL_GRANT) session.access.store(1);
    else if (state==MONITORING_ACCESS_CONTROL_DENY || state==MONITORING_ACCESS_CONTROL_LOSS)
        session.access.store(-1);
}
void on_robot1_access(MONITORING_ACCESS_CONTROL state) {update_access(g_robot1,state);}
void on_robot2_access(MONITORING_ACCESS_CONTROL state) {update_access(g_robot2,state);}

void update_monitoring(RobotSession& session,const LPMONITORING_DATA data) {
    if (!data) return;
    std::lock_guard<std::mutex> guard(session.monitor_mutex);
    for (int i=0;i<6;++i) { session.latest_joint_torque[i]=data->_tCtrl._tTorque._fActualJTS[i]; session.latest_joint_angles[i]=data->_tCtrl._tJoint._fActualPos[i]; }
    session.torque_available=true;
    session.torque_updated=std::chrono::steady_clock::now();
}
void on_robot1_monitoring(const LPMONITORING_DATA data) { update_monitoring(g_robot1,data); }
void on_robot2_monitoring(const LPMONITORING_DATA data) { update_monitoring(g_robot2,data); }

RobotSession& session_for_serial(const std::string& serial) {
    return serial==ROBOT1_SERIAL?g_robot1:g_robot2;
}

void configure_callback(RobotSession& session) {
    if (&session==&g_robot1) {
        session.robot.SetOnMonitoringAccessControl(on_robot1_access);
        session.robot.SetOnMonitoringData(on_robot1_monitoring);
        session.robot.set_on_monitoring_safety_state(on_robot1_safety);
        session.robot.set_on_monitoring_safety_stop_type(on_robot1_safety_stop);
    } else {
        session.robot.SetOnMonitoringAccessControl(on_robot2_access);
        session.robot.SetOnMonitoringData(on_robot2_monitoring);
        session.robot.set_on_monitoring_safety_state(on_robot2_safety);
        session.robot.set_on_monitoring_safety_stop_type(on_robot2_safety_stop);
    }
}

bool connect_and_validate(RobotSession& session,const std::string& ip,
                          const std::string& expected_serial,std::string& error) {
    // IP 改变时明确重连；同一 IP 的已验证连接保持到程序退出。
    if (session.connected && session.ip!=ip) {
        session.robot.CloseConnection();
        session.connected=false;
        session.access.store(0);
        std::lock_guard<std::mutex> data_guard(session.monitor_mutex);
        session.torque_available=false;
    }
    if (!session.connected) {
        configure_callback(session);
        if (!session.robot.OpenConnection(ip)) {error="DRFL connection failed";return false;}
        session.connected=true;
        session.ip=ip;
    }
    SYSTEM_VERSION version{};
    if (!session.robot.GetSystemVersion(&version)) {
        error="Controller version query failed";
        session.robot.CloseConnection();
        session.connected=false;
        session.access.store(0);
        std::lock_guard<std::mutex> data_guard(session.monitor_mutex);
        session.torque_available=false;
        return false;
    }
    if (expected_serial!=version._szRobotSerial) {
        error="Controller identity mismatch: expected "+expected_serial+
              ", received "+std::string(version._szRobotSerial);
        session.robot.CloseConnection();
        session.connected=false;
        session.access.store(0);
        std::lock_guard<std::mutex> data_guard(session.monitor_mutex);
        session.torque_available=false;
        return false;
    }
    session.expected_serial=expected_serial;
    session.model=version._szRobotModel;
    session.controller_version=version._szController;
    return true;
}

bool ensure_authority(RobotSession& session,std::string& error,const std::atomic<bool>* held=nullptr) {
    // 按住点动允许随时撤销准备阶段；松开后不再等到授权再突然起动。
    if(held && !held->load()) { error="操作已取消，不再申请控制权"; return false; }
    if (session.access.load()==1) return true;
    session.access.store(0);
    // 该控制器在示教器持有控制权时会直接拒绝普通 REQUEST。压缩包原程序也采用
    // FORCE_REQUEST 来触发控制器侧的控制权交接询问；是否授予仍由控制器决定。
    if (!session.robot.ManageAccessControl(MANAGE_ACCESS_CONTROL_FORCE_REQUEST)) {
        error="Control-authority request could not be submitted";
        return false;
    }
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(20);
    while (session.access.load()==0 && std::chrono::steady_clock::now()<deadline) {
        if(held && !held->load()) { error="操作已取消，停止等待控制权"; return false; }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (session.access.load()==1) return true;
    error=session.access.load()<0?"控制器/示教器拒绝授予控制权，请检查当前控制客户端":
                                  "等待控制权超过 20 秒，请在示教器上处理控制权交接后重试";
    return false;
}

bool ensure_autonomous_mode(RobotSession& session,std::string& error) {
    // PC 下发轨迹前必须让控制器进入自动运行模式。若仍停留在手动/示教相关模式，
    // 控制器可能把外部轨迹当作静止监控期间的异常位移，进而触发 7056/SOS 停机。
    const ROBOT_MODE mode=session.robot.GetRobotMode();
    if (mode==ROBOT_MODE_AUTONOMOUS) return true;
    motion_diagnostic(session,"SET_AUTONOMOUS_FROM mode="+std::to_string(static_cast<int>(mode)));
    if (!session.robot.SetRobotMode(ROBOT_MODE_AUTONOMOUS)) {
        error="Controller rejected ROBOT_MODE_AUTONOMOUS from mode="+
              std::to_string(static_cast<int>(mode));
        return false;
    }
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while (std::chrono::steady_clock::now()<deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (session.robot.GetRobotMode()==ROBOT_MODE_AUTONOMOUS) return true;
    }
    error="ROBOT_MODE_AUTONOMOUS was not confirmed; current mode="+
          std::to_string(static_cast<int>(session.robot.GetRobotMode()));
    return false;
}

RobotInfo read_info(DRAFramework::CDRFL& robot) {
    RobotInfo info;
    SYSTEM_VERSION version{};
    if (!robot.GetSystemVersion(&version)) {info.error="Controller version query failed";return info;}
    info.connected=true;
    info.controller=version._szController;
    info.model=version._szRobotModel;
    info.serial=version._szRobotSerial;
    info.flange_board=version._szFlangeBoard;
    if (const char* library=robot.GetLibraryVersion()) info.library=library;
    info.state=static_cast<int>(robot.GetRobotState());
    return info;
}

void copy_torque_snapshot(RobotSession* session,RobotPose& pose) {
    if (!session) return;
    std::lock_guard<std::mutex> guard(session->monitor_mutex);
    if (!session->torque_available || std::chrono::steady_clock::now()-session->torque_updated>
        std::chrono::milliseconds(1500)) return;
    pose.torque_available=true;
    pose.torque_age_seconds=std::chrono::duration<double>(
        std::chrono::steady_clock::now()-session->torque_updated).count();
    for (int i=0;i<6;++i) pose.joint_torque[i]=session->latest_joint_torque[i];
}

// 统一处理伺服使能。SAFE_OFF（状态 3）和 SAFE_OFF2（状态 10）都会尝试重新使能：
// SAFE_OFF2 通常是安全控制器（STO/SOS）触发的停机，安全条件未解除时控制器会拒绝，
// 此时把实际状态和安全状态一并返回，便于现场判断是急停、安全门还是安全区域问题。
bool ensure_servo_on(RobotSession& session,std::string& message) {
    ROBOT_STATE state=session.robot.GetRobotState();
    if (state==STATE_STANDBY || state==STATE_MOVING) return true;
    if (state!=STATE_SAFE_OFF && state!=STATE_SAFE_OFF2) {
        message=std::string("Robot ")+session.expected_serial+" is not ready for motion: state="+
                std::to_string(static_cast<int>(state))+"("+robot_state_name(state)+
                "), safety="+std::to_string(session.safety_state.load())+
                "("+safety_state_name(session.safety_state.load())+
                "). 请检查急停、安全门、安全区域与安全 I/O。";
        return false;
    }
    motion_diagnostic(session,std::string("SERVO_ON_FROM ")+robot_state_name(state));
    if (!session.robot.SetRobotControl(CONTROL_SERVO_ON)) {
        message=std::string("Controller rejected CONTROL_SERVO_ON from state=")+
                robot_state_name(state);
        return false;
    }
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    do {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        state=session.robot.GetRobotState();
    } while (state!=STATE_STANDBY && std::chrono::steady_clock::now()<deadline);
    if (state!=STATE_STANDBY) {
        message=std::string("Servo on was not confirmed; state=")+
                std::to_string(static_cast<int>(state))+"("+robot_state_name(state)+
                "), safety="+std::to_string(session.safety_state.load())+
                "("+safety_state_name(session.safety_state.load())+
                "). 安全条件可能仍未解除，请先在示教器上处理。";
        return false;
    }
    return true;
}

// 已验证身份的 session 决定机械臂，port 决定控制柜或法兰及通道。
// SDK 枚举从零开始，界面从 DO1 开始显示。
bool write_gripper_output(RobotSession& session,int port,bool on,std::string& error) {
    if(port<1 || port>22) { error="Invalid digital output"; return false; }
    const bool ok=port<=16
        ? session.robot.SetCtrlBoxDigitalOutput(static_cast<GPIO_CTRLBOX_DIGITAL_INDEX>(port-1),on)
        : session.robot.SetToolDigitalOutput(static_cast<GPIO_TOOL_DIGITAL_INDEX>(port-17),on);
    error=ok?"Digital output accepted":"Digital output rejected";
    return ok;
}

}

RobotInfo query_robot(const std::string& ip) {
    // 已建立的长连接优先复用，避免额外客户端影响当前控制权。
    for (RobotSession* session:{&g_robot1,&g_robot2}) {
        std::lock_guard<std::mutex> guard(session->mutex);
        if (session->connected && session->ip==ip) return read_info(session->robot);
    }
    RobotInfo info;
    DRAFramework::CDRFL temporary;
    if (!temporary.OpenConnection(ip)) {info.error="DRFL connection failed";return info;}
    info=read_info(temporary);
    temporary.CloseConnection();
    return info;
}

RobotPose query_robot_pose(const std::string& ip) {
    // 保留按 IP 查询的兼容入口；实时监控使用带身份的重载，避免重复探测和重连。
    const auto info=query_robot(ip);
    if(!info.connected) { RobotPose pose; pose.error=info.error; return pose; }
    return query_robot_pose(ip,info.serial);
}

RobotPose query_robot_pose(const std::string& ip,const std::string& expected_serial) {
    RobotPose pose;
    if(expected_serial!=ROBOT1_SERIAL && expected_serial!=ROBOT2_SERIAL) {
        pose.error="机械臂序列号不在已配置的两台设备中"; return pose;
    }
    RobotSession& session=session_for_serial(expected_serial);
    // 监控不能排队阻塞点动、停止或控制权交接；忙时由 UI 保留上次读数并标出数据年龄。
    std::unique_lock<std::mutex> guard(session.mutex,std::try_to_lock);
    if(!guard.owns_lock()) {
        pose.busy=true; pose.error="控制器操作中";
        std::lock_guard<std::mutex> monitor(session.monitor_mutex);
        if(session.torque_available && std::chrono::steady_clock::now()-session.torque_updated<std::chrono::seconds(1)) {
            pose.connected=true; pose.serial=expected_serial; pose.joint_angles_available=true;
            std::copy(session.latest_joint_angles.begin(),session.latest_joint_angles.end(),pose.joint_angles);
        }
        return pose;
    }
    if(!connect_and_validate(session,ip,expected_serial,pose.error)) return pose;
    auto* robot=&session.robot;
    pose.connected=true;
    pose.serial=expected_serial;
    pose.model=session.model;
    pose.controller_version=session.controller_version;
    if(const auto library=robot->GetLibraryVersion()) pose.library_version=library;
    pose.state=static_cast<int>(robot->GetRobotState());
    pose.state_name=robot_state_name(pose.state);
    const auto mode=robot->GetRobotMode();
    pose.mode_name=mode==ROBOT_MODE_MANUAL?"手动 / Jog":
                   mode==ROBOT_MODE_AUTONOMOUS?"自动":"其他模式 ("+std::to_string(mode)+")";
    const auto access=session.access.load();
    pose.authority_name=access==1?"本程序持有":access<0?"未持有 / 已丢失":"未申请 / 等待交接";
    pose.safety_state=session.safety_state.load();
    pose.safety_name=pose.safety_state<0?"等待监控":safety_state_name(pose.safety_state);
    if(const auto current=robot->GetCurrentPose(ROBOT_SPACE_TASK)) {
        pose.pose_available=true;
        pose.x=current->_fPosition[0];
        pose.y=current->_fPosition[1];
        pose.z=current->_fPosition[2];
        pose.rx=current->_fPosition[3];
        pose.ry=current->_fPosition[4];
        pose.rz=current->_fPosition[5];
        // TASK 空间返回的是控制器当前激活工具坐标系的位姿。把工具名称一并显示，
        // 方便核对示教器中是否真的选中了夹爪对应的 TCP，而不是法兰默认工具。
        pose.active_tool=robot->GetCurrentTCP();
    } else pose.error="控制器已连接，暂未读到 TCP 位姿";
    // GetCurrentPose 返回 SDK 内部缓冲区，因此 TCP 已先复制，再查询关节角。
    if(const auto joints=robot->GetCurrentPose(ROBOT_SPACE_JOINT)) {
        pose.joint_angles_available=true;
        for(int i=0;i<6;++i) pose.joint_angles[i]=joints->_fPosition[i];
    }
    copy_torque_snapshot(&session,pose);
    return pose;
}

bool move_robot2_to_pose(const std::string& ip, const RobotPose& target,
                         double speed, double acceleration, std::string& message) {
    RobotSession& session=g_robot2;
    std::unique_lock<std::mutex> guard(session.mutex);
    if (!connect_and_validate(session,ip,ROBOT2_SERIAL,message)) return false;
    if (!ensure_authority(session,message)) return false;
    if (!ensure_autonomous_mode(session,message)) return false;
    if(grasp_cancelled.load()) { message="Cancelled before servo enable"; return false; }
    if (!ensure_servo_on(session,message)) { message="Manual move blocked: "+message; return false; }
    if(grasp_cancelled.load()) { message="Cancelled during servo enable"; return false; }
    if (session.robot.GetRobotState()!=STATE_STANDBY) {
        message="Manual move blocked: robot 2 is not STANDBY (state="+
                std::to_string(static_cast<int>(session.robot.GetRobotState()))+")";
        return false;
    }
    if (!std::isfinite(target.x)||!std::isfinite(target.y)||!std::isfinite(target.z)||
        !std::isfinite(target.rx)||!std::isfinite(target.ry)||!std::isfinite(target.rz)||
        !std::isfinite(speed)||!std::isfinite(acceleration)||speed<=0||acceleration<=0) {
        message="Invalid manual move target or motion parameters";
        return false;
    }

    std::array<float,6> goal{static_cast<float>(target.x),static_cast<float>(target.y),
        static_cast<float>(target.z),static_cast<float>(target.rx),
        static_cast<float>(target.ry),static_cast<float>(target.rz)};
    float velocity[2]{static_cast<float>(speed),5.0F};
    float acc[2]{static_cast<float>(acceleration),5.0F};
    motion_diagnostic(session,"MANUAL_MOVE goal=["+std::to_string(goal[0])+","+
                      std::to_string(goal[1])+","+std::to_string(goal[2])+","+
                      std::to_string(goal[3])+","+std::to_string(goal[4])+","+
                      std::to_string(goal[5])+"]");
    if (!session.robot.MoveLAsync(goal.data(),velocity,acc,0.0F,
                                  MOVE_MODE_ABSOLUTE,MOVE_REFERENCE_BASE)) {
        message="Controller rejected manual MoveL";
        return false;
    }

    const auto deadline=std::chrono::steady_clock::now()+std::chrono::minutes(5);
    auto next_log=std::chrono::steady_clock::now();
    while (true) {
        guard.unlock();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        guard.lock();
        if (grasp_cancelled.load()) {
            if(session.robot.GetRobotState()==STATE_MOVING) session.robot.MoveStop(STOP_TYPE_QUICK);
            message="Manual move cancelled";
            return false;
        }
        const auto state_now=session.robot.GetRobotState();
        const auto actual=session.robot.GetCurrentPose(ROBOT_SPACE_TASK);
        if(std::chrono::steady_clock::now()>=next_log) {
            motion_diagnostic(session,"MANUAL_MONITOR");
            next_log=std::chrono::steady_clock::now()+std::chrono::seconds(1);
        }
        if (!actual || (state_now!=STATE_MOVING && state_now!=STATE_STANDBY) ||
            std::chrono::steady_clock::now()>deadline) {
            message="Manual move interrupted;"+controller_diagnostic(session);
            motion_diagnostic(session,"MANUAL_ABORT "+message);
            if(state_now==STATE_MOVING) session.robot.MoveStop(STOP_TYPE_QUICK);
            return false;
        }
        double error=0;
        for(int i=0;i<6;++i) {
            const double d=actual->_fPosition[i]-goal[i];
            error+=d*d;
        }
        if (state_now==STATE_STANDBY && std::isfinite(error) && error<=0.5) {
            message="Manual base-coordinate MoveL completed";
            return true;
        }
    }
}

bool run_robot_jog(const std::string& ip,const std::string& expected_serial,
                   int axis,int direction,double percent,const std::atomic<bool>& held,
                   std::string& message,bool joint_space) {
    if(axis<0||axis>5||(direction!=1 && direction!=-1)||!std::isfinite(percent)||percent<=0||percent>100 ||
       (expected_serial!=ROBOT1_SERIAL && expected_serial!=ROBOT2_SERIAL)) {
        message="点动参数无效：轴为 0..5，方向为 ±1，速度为 (0,100]%"; return false;
    }
    RobotSession& session=session_for_serial(expected_serial);
    static const JOG_AXIS joint_axes[6]{
        JOG_AXIS_JOINT_1,JOG_AXIS_JOINT_2,JOG_AXIS_JOINT_3,
        JOG_AXIS_JOINT_4,JOG_AXIS_JOINT_5,JOG_AXIS_JOINT_6};
    static const JOG_AXIS task_axes[6]{
        JOG_AXIS_TASK_X,JOG_AXIS_TASK_Y,JOG_AXIS_TASK_Z,
        JOG_AXIS_TASK_RX,JOG_AXIS_TASK_RY,JOG_AXIS_TASK_RZ};
    // 两台机械臂都按各自基座轴点动。控制器的基座 Z 轴与 J1 同轴：两台 M1013
    // 都是竖直安装（J1 轴竖直），所以 X/Y/Z 和 Rx/Ry/Rz 都不需要跨设备交换。
    const JOG_AXIS jog_axis=joint_space?joint_axes[axis]:task_axes[axis];
    const auto prepare=[&] {
        std::lock_guard<std::mutex> guard(session.mutex);
        if(!held.load() || !connect_and_validate(session,ip,expected_serial,message)) return false;
        if(!ensure_authority(session,message,&held) || !held.load()) return false;
        // 点动使用手动模式；伺服必须由“打开伺服”按钮预先开启，点动不隐式恢复保护停机。
        if(session.robot.GetRobotState()!=STATE_STANDBY) {
            message="请先打开伺服并确认 STANDBY；"+controller_diagnostic(session); return false;
        }
        if(session.robot.GetRobotMode()!=ROBOT_MODE_MANUAL) {
            if(!held.load()) return false;
            if(!session.robot.SetRobotMode(ROBOT_MODE_MANUAL)) {
                message="控制器拒绝切换手动 Jog 模式；"+controller_diagnostic(session); return false;
            }
            const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
            while(held.load() && session.robot.GetRobotMode()!=ROBOT_MODE_MANUAL &&
                  std::chrono::steady_clock::now()<deadline)
                std::this_thread::sleep_for(std::chrono::milliseconds(30));
        }
        if(!held.load()) return false;
        if(session.robot.GetRobotMode()!=ROBOT_MODE_MANUAL) {
            message="手动模式切换未得到确认"; return false;
        }
        return true;
    };
    const auto start=[&] {
        std::lock_guard<std::mutex> guard(session.mutex);
        // 这是发送非零速度前的最后一道松开检查，不能只在开始申请控制权时检查。
        if(!held.load()) return false;
        if(session.access.load()!=1 || session.robot.GetRobotState()!=STATE_STANDBY) {
            message="起动前状态或控制权已变化；"+controller_diagnostic(session); return false;
        }
        const bool accepted=session.robot.Jog(
            jog_axis,MOVE_REFERENCE_BASE,static_cast<float>(direction*percent));
        if(!accepted) {
            message="控制器拒绝基坐标 Jog；"+controller_diagnostic(session); return false;
        }
        return true;
    };
    const auto monitor=[&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if(!held.load()) return false;
        std::lock_guard<std::mutex> guard(session.mutex);
        const auto state=session.robot.GetRobotState();
        if(session.access.load()!=1 || (state!=STATE_STANDBY && state!=STATE_MOVING) ||
           session.robot.GetRobotMode()!=ROBOT_MODE_MANUAL) {
            message="点动中断：控制权、状态或模式已变化；"+controller_diagnostic(session); return false;
        }
        return true;
    };
    const auto stop=[&] {
        std::lock_guard<std::mutex> guard(session.mutex);
        // 正常松开先发同一轴速度 0；控制器拒绝时补发 QUICK，绝不重发非零速度。
        const bool stopped=session.robot.Jog(jog_axis,MOVE_REFERENCE_BASE,0.0F);
        if(stopped ||
           session.robot.MoveStop(STOP_TYPE_QUICK)) return true;
        message+="；Jog(0) 与 QUICK 停止均被拒绝，请使用现场停止装置"; return false;
    };
    const auto result=hold_to_run(held,prepare,start,monitor,stop);
    if(result==HoldResult::Cancelled) { message="已松开按钮，本次点动准备已取消"; return true; }
    if(result==HoldResult::Stopped && message.empty()) message="已发送零速度停止指令";
    return result==HoldResult::Stopped;
}

// 执行（或从 g_grasp_plan.stage 继续执行）计划：三段运动 → 停顿 1 秒 → 接通夹爪。
// 中途被“立即停止”或被控制器打断时保留计划，并把 stage 停在未完成的那一段，
// 供 resume_grasp_plan 续跑；不会从头重算抬升高度，路径与姿态保持一致。
bool execute_grasp_plan(RobotSession& session,std::unique_lock<std::mutex>& guard,std::string& message) {
    while (g_grasp_plan.stage<3) {
        const size_t segment=static_cast<size_t>(g_grasp_plan.stage);
        motion_diagnostic(session,"SEGMENT "+std::to_string(segment+1)+
                          " goal=["+std::to_string(g_grasp_plan.path[segment][0])+","+
                          std::to_string(g_grasp_plan.path[segment][1])+","+
                          std::to_string(g_grasp_plan.path[segment][2])+","+
                          std::to_string(g_grasp_plan.path[segment][3])+","+
                          std::to_string(g_grasp_plan.path[segment][4])+","+
                          std::to_string(g_grasp_plan.path[segment][5])+"]");
        if (grasp_cancelled.load()) {
            message="Cancelled before segment "+std::to_string(segment+1)+"；可按“继续上次运动”恢复";
            return false;
        }
        auto goal=g_grasp_plan.path[segment];
        // 线速度和线加速度直接采用界面输入值，不再额外限速。
        float velocity[2]{static_cast<float>(g_grasp_plan.speed),5.0F};
        float acc[2]{static_cast<float>(g_grasp_plan.acceleration),5.0F};
        // 异步发送后释放会话锁；UI 停止请求不会被整段运动阻塞。
        if (!session.robot.MoveLAsync(goal.data(),velocity,acc,0.0F,MOVE_MODE_ABSOLUTE,MOVE_REFERENCE_BASE)) {
            message="Controller rejected segment "+std::to_string(segment+1); return false;
        }
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::minutes(5);
        bool reached=false;
        auto next_log=std::chrono::steady_clock::now();
        while (!reached) {
            guard.unlock();
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            guard.lock();
            if (grasp_cancelled.load()) {
                if(session.robot.GetRobotState()==STATE_MOVING) session.robot.MoveStop(STOP_TYPE_QUICK);
                message="Stopped during segment "+std::to_string(segment+1)+"；可按“继续上次运动”从本段继续";
                motion_diagnostic(session,"CANCELLED "+message);
                return false;
            }
            const auto state_now=session.robot.GetRobotState();
            const auto actual=session.robot.GetCurrentPose(ROBOT_SPACE_TASK);
            if(std::chrono::steady_clock::now()>=next_log) {
                motion_diagnostic(session,"MONITOR segment="+std::to_string(segment+1));
                next_log=std::chrono::steady_clock::now()+std::chrono::seconds(1);
            }
            if (!actual || (state_now!=STATE_MOVING && state_now!=STATE_STANDBY) ||
                std::chrono::steady_clock::now()>deadline) {
                // 先记录停机前状态。控制器已进入保护状态时不再补发停止命令，
                // 以免后发命令掩盖原始报警；仍在运动且反馈失败/超时才主动停止。
                message="Motion interrupted; segment="+std::to_string(segment+1)+
                        controller_diagnostic(session)+"；处理完控制器状态后可按“继续上次运动”从本段继续";
                motion_diagnostic(session,"ABORT "+message);
                if(state_now==STATE_MOVING) session.robot.MoveStop(STOP_TYPE_QUICK);
                return false;
            }
            const double angle=orientation_error(actual->_fPosition,g_grasp_plan.start.data());
            if(!std::isfinite(angle)||angle>1.0) {
                motion_diagnostic(session,"APPLICATION_ORIENTATION_STOP angle="+std::to_string(angle));
                session.robot.MoveStop(STOP_TYPE_QUICK);
                message="Application requested stop: TCP orientation error="+std::to_string(angle)+
                    " deg; gripper skipped"+controller_diagnostic(session);
                return false;
            }
            double error=0;
            for(int j=0;j<3;++j) {
                const double difference=actual->_fPosition[j]-goal[j]; error+=difference*difference;
            }
            reached=state_now==STATE_STANDBY && std::isfinite(error) && error<=0.25;
        }
        g_grasp_plan.stage=static_cast<int>(segment)+1;
    }
    // 到位后可中断地停顿一秒；任意时刻按停止都会锁存取消，不再打开夹爪。
    for(int i=0;i<34;++i) {
        guard.unlock(); std::this_thread::sleep_for(std::chrono::milliseconds(30)); guard.lock();
        if(grasp_cancelled.load()) {
            message="Stopped during dwell；可按“继续上次运动”完成停顿与夹爪动作";
            return false;
        }
    }
    if(session.robot.GetRobotState()!=STATE_STANDBY) { message="Not stationary; gripper skipped"; return false; }
    const auto settled=session.robot.GetCurrentPose(ROBOT_SPACE_TASK);
    if(!settled) { message="Final TCP unavailable; gripper skipped"; return false; }
    double final_error=0;
    for(int i=0;i<3;++i) {
        const double d=settled->_fPosition[i]-g_grasp_plan.path[2][i]; final_error+=d*d;
    }
    const double final_angle=orientation_error(settled->_fPosition,g_grasp_plan.start.data());
    if(!std::isfinite(final_error)||final_error>0.25||!std::isfinite(final_angle)||final_angle>1.0) {
        message="TCP moved during dwell; gripper skipped"; return false;
    }
    std::string gripper_error;
    // 到位后向计划保存的端口发送关闭电平。
    if (!write_gripper_output(session,g_grasp_plan.output_port,false,gripper_error)) {
        message="Motion completed, but gripper activation failed: "+gripper_error;
        return false;
    }
    g_grasp_plan.valid=false;
    message="Robot "+std::to_string(g_grasp_plan.arm_index)+
            " reached the calculated TCP pose; "+gripper_error;
    return true;
}

bool move_robot_and_close_gripper(int arm_index, const std::string& ip, const RobotPose& target,
                                  double speed, double acceleration, int output_port,
                                  std::string& message) {
    if (arm_index!=1 && arm_index!=2) {
        message="未知机械臂编号：只能指定 1 或 2";
        return false;
    }
    if(output_port<1 || output_port>22) { message="Select a valid output"; return false; }
    RobotSession& session=arm_index==1?g_robot1:g_robot2;
    const std::string serial=robot_serial_for_arm(arm_index);
    std::unique_lock<std::mutex> guard(session.mutex);
    if (!connect_and_validate(session,ip,serial,message)) return false;
    if (!ensure_authority(session,message)) return false;
    if (!ensure_autonomous_mode(session,message)) return false;
    // 操作员已经通过“执行相对位移抓取”确认了本次真实运动，因此 SAFE_OFF / SAFE_OFF2
    // 会在同一控制会话中尝试重新使能伺服。
    if(grasp_cancelled.load()) { message="Cancelled before servo enable"; return false; }
    if (!ensure_servo_on(session,message)) { message="Motion blocked: "+message; return false; }
    if(grasp_cancelled.load()) { message="Cancelled during servo enable"; return false; }

    // 从起动时的真实 TCP 冻结姿态，不能把旧基准姿态插值到当前姿态。
    // 三个角按控制器原始姿态约定原样传递，不当作独立 XYZ 欧拉角重新计算。
    const auto current=session.robot.GetCurrentPose(ROBOT_SPACE_TASK);
    if (!current) { message="Cannot read starting TCP"; return false; }
    std::array<float,6> start{};
    std::copy_n(current->_fPosition,6,start.begin());
    for (float v:start) if (!std::isfinite(v)) { message="Invalid starting TCP"; return false; }
    if (!std::isfinite(target.x)||!std::isfinite(target.y)||!std::isfinite(target.z)||
        !std::isfinite(speed)||!std::isfinite(acceleration)||speed<=0||acceleration<=0) {
        message="Invalid motion parameters"; return false;
    }
    if (!target.active_tool.empty() && session.robot.GetCurrentTCP()!=target.active_tool) {
        message="Active TCP changed since reference capture; record reference again"; return false;
    }
    // 当前工作台按水平安装处理：上方为机器人基座 +Z。抬升严格为 100 mm。
    // 若目标高于抬升后的平面，拒绝执行，防止第三段反而向上运动。
    auto raised=start; raised[2]+=100.0F;
    if (target.z>=raised[2]) { message="Target is above clearance plane"; return false; }
    auto above=raised; above[0]=static_cast<float>(target.x); above[1]=static_cast<float>(target.y);
    auto final_pose=above; final_pose[2]=static_cast<float>(target.z);

    // 固化本次计划。停止后可按“继续上次运动”从 stage 续跑，不会重算抬升高度。
    g_grasp_plan=GraspPlan{};
    g_grasp_plan.valid=true;
    g_grasp_plan.arm_index=arm_index;
    g_grasp_plan.serial=serial;
    g_grasp_plan.ip=ip;
    g_grasp_plan.output_port=output_port;
    g_grasp_plan.speed=speed;
    g_grasp_plan.acceleration=acceleration;
    g_grasp_plan.start=start;
    g_grasp_plan.path={raised,above,final_pose};
    g_grasp_plan.stage=0;

    motion_diagnostic(session,"START tcp="+session.robot.GetCurrentTCP()+
                      " target=["+std::to_string(target.x)+","+std::to_string(target.y)+","+
                      std::to_string(target.z)+"]");
    const bool ok=execute_grasp_plan(session,guard,message);
    if(!ok) motion_diagnostic(session,"PLAN_PAUSED stage="+std::to_string(g_grasp_plan.stage)+
                                     " valid="+std::to_string(g_grasp_plan.valid?1:0));
    return ok;
}

int resumable_grasp_arm() { return g_grasp_plan.valid ? g_grasp_plan.arm_index : 0; }

bool resume_grasp_plan(std::string& message) {
    if (!g_grasp_plan.valid) {
        message="没有可恢复的运动：上一次抓取已经完成，或还没有执行过抓取。";
        return false;
    }
    // 续跑必须回到原计划的那台机械臂，并按计划里保存的序列号核对设备身份。
    if (g_grasp_plan.arm_index!=1 && g_grasp_plan.arm_index!=2) {
        message="计划中的机械臂编号无效，未执行续跑";
        return false;
    }
    RobotSession& session=g_grasp_plan.arm_index==1?g_robot1:g_robot2;
    std::unique_lock<std::mutex> guard(session.mutex);
    const std::string serial=g_grasp_plan.serial.empty()
        ? std::string(robot_serial_for_arm(g_grasp_plan.arm_index)) : g_grasp_plan.serial;
    if (!connect_and_validate(session,g_grasp_plan.ip,serial,message)) return false;
    if (!ensure_authority(session,message)) return false;
    if (!ensure_autonomous_mode(session,message)) return false;
    if (!ensure_servo_on(session,message)) { message="无法继续：伺服未能使能。"+message; return false; }
    motion_diagnostic(session,"RESUME arm="+std::to_string(g_grasp_plan.arm_index)+
                              " from stage="+std::to_string(g_grasp_plan.stage));
    const bool ok=execute_grasp_plan(session,guard,message);
    if(!ok) motion_diagnostic(session,"PLAN_PAUSED stage="+std::to_string(g_grasp_plan.stage)+
                                     " valid="+std::to_string(g_grasp_plan.valid?1:0));
    return ok;
}

bool stop_robot_motion(const std::string& ip,const std::string& expected_serial,std::string& message) {
    if(expected_serial!=ROBOT1_SERIAL && expected_serial!=ROBOT2_SERIAL) {
        message="未知机械臂身份，未发送停止指令"; return false;
    }
    // 两台机械臂共用同一份分段抓取计划；无论停的是哪一台，都先锁存取消标记，
    // 让抓取线程在下一次轮询时不再下发新的一段运动。
    grasp_cancelled.store(true);
    RobotSession& session=session_for_serial(expected_serial);
    std::lock_guard<std::mutex> guard(session.mutex);
    if (!connect_and_validate(session,ip,expected_serial,message)) return false;
    // 快速停止接口不发送任何新轨迹；即使此前的控制权发生切换，也先尝试把停止
    // 请求送入控制器。若控制器拒绝，会把原因通过返回信息留给操作者处理。
    if (!session.robot.MoveStop(STOP_TYPE_QUICK)) {
        message="Controller rejected QUICK stop";
        return false;
    }
    message="QUICK 停止指令已被指定控制器接受";
    return true;
}

// 仅在 UI 启动一个全新的、人工确认的流程前清除取消锁存。
void prepare_grasp() { grasp_cancelled.store(false); }

bool set_gripper_output(const std::string& ip,int arm_index,int output_port,bool on,std::string& error) {
    if((arm_index!=1 && arm_index!=2) || output_port<1 || output_port>22) { error="Invalid arm or output"; return false; }
    RobotSession& session=arm_index==1?g_robot1:g_robot2;
    std::lock_guard<std::mutex> guard(session.mutex);
    if (!connect_and_validate(session,ip,robot_serial_for_arm(arm_index),error)) return false;
    if (!ensure_authority(session,error)) return false;
    if (!ensure_autonomous_mode(session,error)) return false;
    // 当前 DRFL 版本没有同步读取数字输出的接口，因此这里只能确认控制器接受命令。
    // 夹爪是否动作仍需现场核对供电、电平、接线和 ON/OFF 极性。
    return write_gripper_output(session,output_port,on,error);
}

bool enable_robot_servo(const std::string& ip,const std::string& expected_serial,
                        std::string& message,const std::atomic<bool>* allowed) {
    RobotSession& session=session_for_serial(expected_serial);
    std::lock_guard<std::mutex> guard(session.mutex);
    if (!connect_and_validate(session,ip,expected_serial,message)) return false;

    // 伺服已开也要取得控制权；否则后续点动仍须等待示教器，容易被误认为按钮失效。
    if (!ensure_authority(session,message,allowed)) return false;
    if(allowed && !allowed->load()) { message="伺服申请已取消"; return false; }
    if (session.robot.GetRobotState()==STATE_STANDBY) {
        message="伺服已开启，本程序已取得控制权"; return true;
    }
    // 伺服按钮不预先切到自动模式。手动点动与自动抓取分别在自己的入口选择模式。
    // SAFE_OFF（3）与 SAFE_OFF2（10）都尝试使能。SAFE_OFF2 多由安全功能（SOS/STO）
    // 触发，安全条件未解除时控制器会拒绝；返回信息会带上实际状态与安全状态。
    if (!ensure_servo_on(session,message)) { message="Servo blocked: "+message; return false; }
    message="Servo on confirmed; control session will remain connected";
    return true;
}

bool disable_robot_servo(const std::string& ip,const std::string& expected_serial,std::string& message,
                         const std::atomic<bool>* allowed) {
    if(expected_serial!=ROBOT1_SERIAL && expected_serial!=ROBOT2_SERIAL) {
        message="未知机械臂身份，未发送伺服命令"; return false;
    }
    RobotSession& session=session_for_serial(expected_serial);
    std::unique_lock<std::mutex> guard(session.mutex);
    if(!connect_and_validate(session,ip,expected_serial,message)) return false;
    const auto off=[](ROBOT_STATE state) { return state==STATE_SAFE_OFF || state==STATE_SAFE_OFF2; };
    if(off(session.robot.GetRobotState())) { message="伺服当前已关闭"; return true; }
    if(!ensure_authority(session,message,allowed)) return false;
    if(allowed && !allowed->load()) { message="伺服操作已取消"; return false; }
    // 当前随项目提供的 DRFLEx 明确提供 servo_off；不能虚构 CONTROL_SERVO_OFF 枚举。
    // SLOW 请求先减速停车再关闭伺服，始终操作经序列号核验的那台机械臂。
    if(!session.robot.servo_off(STOP_TYPE_SLOW)) { message="控制器拒绝关闭伺服"; return false; }
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(std::chrono::steady_clock::now()<deadline) {
        if(off(session.robot.GetRobotState())) { message="已确认伺服关闭（SAFE_OFF）"; return true; }
        guard.unlock(); std::this_thread::sleep_for(std::chrono::milliseconds(50)); guard.lock();
    }
    message="关闭指令已发送，但 5 秒内未确认 SAFE_OFF；"+controller_diagnostic(session);
    return false;
}

bool run_robot_drl(const std::string& ip,const std::string& expected_serial,
                   const std::string& program,std::string& message) {
    // 控制器对 DRL 文本有长度限制，提前拒绝明显超限的内容，避免把半条程序送进去。
    if(expected_serial!=ROBOT1_SERIAL && expected_serial!=ROBOT2_SERIAL) {
        message="未知机械臂身份，未发送 DRL 程序"; return false;
    }
    if(program.empty()) { message="DRL 程序为空，未发送"; return false; }
    if(program.size()>1000000) { message="DRL 程序超过 1 MB，控制器不会接受"; return false; }
    RobotSession& session=session_for_serial(expected_serial);
    std::lock_guard<std::mutex> guard(session.mutex);
    if(!connect_and_validate(session,ip,expected_serial,message)) return false;
    if(!ensure_authority(session,message)) return false;
    // 从未运行过 DRL 时控制器可能返回 LAST；只有 PLAY/HOLD 才算真正占用程序槽。
    const DRL_PROGRAM_STATE program_state=session.robot.GetProgramState();
    if(program_state==DRL_PROGRAM_STATE_PLAY || program_state==DRL_PROGRAM_STATE_HOLD) {
        message="该机械臂上已有 DRL 程序在运行或暂停，请先在编辑窗口停止程序";
        return false;
    }
    if(!ensure_autonomous_mode(session,message)) return false;
    if(!ensure_servo_on(session,message)) { message="无法运行 DRL：伺服未使能。"+message; return false; }
    const ROBOT_STATE state=session.robot.GetRobotState();
    if(state!=STATE_STANDBY) {
        message="无法运行 DRL：控制器不在 STANDBY，state="+std::to_string(static_cast<int>(state))+
                "("+robot_state_name(state)+")";
        return false;
    }
    motion_diagnostic(session,"DRL_START bytes="+std::to_string(program.size()));
    // DRFL 只能报告“启动请求已提交”。程序是否真正开始执行、是否被安全功能打断，
    // 仍要结合程序状态、示教器画面和现场动作确认。
    if(!session.robot.PlayDrlStart(ROBOT_SYSTEM_REAL,program)) {
        message="控制器拒绝 DRL 启动请求；"+controller_diagnostic(session);
        return false;
    }
    message="DRL 启动请求已被控制器接受（"+std::to_string(program.size())+
            " 字节）。请在示教器确认程序状态，现场保持急停可触及。";
    return true;
}

bool stop_robot_drl(const std::string& ip,const std::string& expected_serial,std::string& message) {
    if(expected_serial!=ROBOT1_SERIAL && expected_serial!=ROBOT2_SERIAL) {
        message="未知机械臂身份，未发送 DRL 停止指令"; return false;
    }
    RobotSession& session=session_for_serial(expected_serial);
    std::lock_guard<std::mutex> guard(session.mutex);
    if(!connect_and_validate(session,ip,expected_serial,message)) return false;
    const DRL_PROGRAM_STATE program=session.robot.GetProgramState();
    bool ok=true;
    std::string detail;
    if(program==DRL_PROGRAM_STATE_PLAY || program==DRL_PROGRAM_STATE_HOLD) {
        if(!session.robot.PlayDrlStop(STOP_TYPE_QUICK)) { ok=false; detail+="控制器拒绝 PlayDrlStop；"; }
    }
    // 力控程序被中断时控制器可能仍保留柔顺/力控状态，残留的力控会让后续手动操作
    // 表现出“推着走”或持续压向工件，因此停止流程里尽力显式释放。未处于力控时
    // 这两个接口可能返回 false，属于正常情况，不当作停止失败。
    session.robot.release_force(0.0f);
    session.robot.release_compliance_ctrl();
    if(!session.robot.MoveStop(STOP_TYPE_QUICK) &&
       session.robot.GetRobotState()==STATE_MOVING) {
        ok=false; detail+="QUICK 运动停止被拒绝；";
    }
    if(!ok) { message=detail+controller_diagnostic(session); return false; }
    message="DRL 程序已停止，力控/柔顺控制已请求释放";
    return true;
}

bool read_robot_drl_state(const std::string& expected_serial,int& state,std::string& message) {
    if(expected_serial!=ROBOT1_SERIAL && expected_serial!=ROBOT2_SERIAL) {
        message="机械臂序列号不在已配置的两台设备中"; return false;
    }
    RobotSession& session=session_for_serial(expected_serial);
    std::unique_lock<std::mutex> guard(session.mutex,std::try_to_lock);
    if(!guard.owns_lock()) {
        // 点动、抓取或处理 DRL 启动请求期间 SDK 会话被占用，界面保持上一次显示。
        message="机械臂正忙，程序状态暂不可查询";
        return false;
    }
    if(!session.connected) { message="机械臂尚未连接"; return false; }
    const DRL_PROGRAM_STATE program=session.robot.GetProgramState();
    state=program==DRL_PROGRAM_STATE_PLAY?kDrlPlay:
          program==DRL_PROGRAM_STATE_HOLD?kDrlHold:kDrlStop;
    message.clear();
    return true;
}
