#pragma once
#include <atomic>

// 与硬件无关的“按住运行”时序。设备层注入准备、启动、监控和停止操作，
// 离线测试可以在准备期间模拟松开，检查绝不出现授权之后的延迟起动。
enum class HoldResult { Cancelled, PreparationFailed, StartFailed, Stopped, StopFailed };

template<class Prepare,class Start,class Monitor,class Stop>
HoldResult hold_to_run(const std::atomic<bool>& held,Prepare prepare,Start start,Monitor monitor,Stop stop) {
    if(!held.load()) return HoldResult::Cancelled;
    const bool ready=prepare();
    // 该检查必须在准备之后：建立连接或等待示教器授权时，鼠标可能早已松开。
    if(!held.load()) return HoldResult::Cancelled;
    if(!ready) return HoldResult::PreparationFailed;
    bool start_attempted=false;
    try {
        start_attempted=true;
        if(!start()) return held.load()?HoldResult::StartFailed:HoldResult::Cancelled;
        while(held.load() && monitor()) {}
    } catch(...) {
        // 一旦尝试过启动，监控或启动异常也必须经过停止路径，再把异常交给调用者报告。
        if(start_attempted) stop();
        throw;
    }
    return stop()?HoldResult::Stopped:HoldResult::StopFailed;
}
