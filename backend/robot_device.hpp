#pragma once
#include <string>
#include <atomic>

// 控制器信息来自设备实时查询，不把压缩包中的演示 IP 视为已验证配置。
struct RobotInfo {
    bool connected{};
    std::string controller, model, serial, flange_board, library;
    int state = -1;
    std::string error;
};

struct RobotPose {
    bool connected{};
    double x{}, y{}, z{}, rx{}, ry{}, rz{};
    bool torque_available{};
    double torque_age_seconds{}; // 从监控回调采样到生成快照的间隔，用于界面判断力矩是否过期。
    double joint_torque[6]{};
    std::string active_tool;
    int state = -1;
    std::string error;
    // 通信、位姿和监控数据分别标记，防止把暂无位姿误报成网络断开。
    bool pose_available{}, busy{}, joint_angles_available{};
    double joint_angles[6]{}; // 基于编码器的六个关节角，单位度。
    std::string serial, state_name, mode_name, authority_name;
    std::string model, controller_version, library_version;
    int safety_state=-1;
    std::string safety_name;
};

RobotInfo query_robot(const std::string& ip);
RobotPose query_robot_pose(const std::string& ip);
// 按已知身份读取指定机械臂的长连接快照。忙时立即返回 busy，不等待运动线程。
RobotPose query_robot_pose(const std::string& ip,const std::string& expected_serial);

// 两台机械臂共用的按住点动入口。速度为 SDK 规定的百分比（0,100]，坐标为基座。
// held 由 UI 在松开、失去鼠标捕获或窗口失活时清零。准备阶段松开就取消，
// 已开始时发送 Jog(0)；控制器拒绝停止时再尝试 QUICK 停止并报告错误。
bool run_robot_jog(const std::string& ip,const std::string& expected_serial,
                   int axis,int direction,double percent,const std::atomic<bool>& held,
                   std::string& message,bool joint_space=false);
// 停止由序列号指定的机械臂；调用方冻结本次选择，避免下拉框切换导致停错设备。
bool stop_robot_motion(const std::string& ip,const std::string& expected_serial,std::string& message);
// 关闭指定机械臂伺服，调用 SDK 的 servo_off 并核对反馈；不会改变任何夹爪输出。
bool disable_robot_servo(const std::string& ip,const std::string& expected_serial,std::string& message,
                         const std::atomic<bool>* allowed=nullptr);

// 抓取绑定所选机械臂与输出口。1~16 是控制柜 DO1~16，17~22 是法兰 DO1~6。
// 续跑继续使用原计划中的输出口，操作界面的后续选择不会修改原计划。
bool move_robot_and_close_gripper(int arm_index, const std::string& ip, const RobotPose& target,
                                  double speed, double acceleration, int output_port,
                                  std::string& message);

// 按基坐标系下的绝对 TCP 位姿移动机械臂 2。target 的 X/Y/Z/Rx/Ry/Rz
// 都会直接发送给控制器，适合现场手动调试；不控制夹爪 DO4。
bool move_robot2_to_pose(const std::string& ip, const RobotPose& target,
                         double speed, double acceleration, std::string& message);

// 分段抓取共用的取消标记：每次人工确认启动后重置，不能在运行中调用。
void prepare_grasp();

// 当前可继续的分段抓取属于哪台机械臂；0 表示没有可继续的运动。计划里保存了机械臂、
// 控制器地址、夹爪和路径，续跑不会重新规划。
int resumable_grasp_arm();
// 从上次停住的那一段继续运动，直到夹爪动作完成。续跑复用原计划的抬升高度、
// 路径与锁定姿态，不会以当前位置重新规划。返回 false 时 message 说明原因。
bool resume_grasp_plan(std::string& message);

// 手动 IO 使用相同的端口编号。发出指令前通过序列号核对机械臂身份。
bool set_gripper_output(const std::string& ip, int arm_index, int output_port, bool on,
                        std::string& error);

// 为指定机械臂申请普通控制权并打开伺服；连接会保持到程序退出。
// expected_serial 用于防止 IP 填错后操作另一台设备。
// 若已是 STANDBY，仅申请控制权并返回成功；其他状态按设备反馈验证是否允许使能。
bool enable_robot_servo(const std::string& ip, const std::string& expected_serial,
                        std::string& message,const std::atomic<bool>* allowed=nullptr);

// ---- DRL 运动程序（与 DART Studio 相同的脚本，由控制器直接解释执行） ----
// 程序状态数值与 DRFL 的 DRL_PROGRAM_STATE 一致，界面直接使用。
constexpr int kDrlPlay = 0;
constexpr int kDrlStop = 1;
constexpr int kDrlHold = 2;

// 把 DRL 文本发送到指定机械臂并启动。先核对控制器序列号，再申请控制权、
// 切换自动模式并确认伺服使能。控制器只确认“启动请求已提交”，真实执行状态
// 仍需用 read_robot_drl_state 或示教器核对。
bool run_robot_drl(const std::string& ip,const std::string& expected_serial,
                   const std::string& program,std::string& message);
// 停止指定机械臂上的 DRL 程序：PlayDrlStop(QUICK) → 释放力控/柔顺 → QUICK 停止。
bool stop_robot_drl(const std::string& ip,const std::string& expected_serial,std::string& message);
// 轻量查询 DRL 程序状态。点动/抓取占用会话时返回 false，调用方保留上一次显示。
bool read_robot_drl_state(const std::string& expected_serial,int& state,std::string& message);
