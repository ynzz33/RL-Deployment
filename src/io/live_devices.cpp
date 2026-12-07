#include "live_devices.hpp"
#include "dm_can_receiver.hpp"
#include "serial.hpp"
#include "hi229.hpp"
#include "dr16.hpp"
#include "diagnostics/async_recorder.hpp"
#include "runtime/motor_frame_kind.hpp"
#include "io/can/usb_identity.hpp"
#include <atomic>
#include <chrono>
#include <filesystem>
#include <stdexcept>
#include <thread>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>

namespace direct::control {
namespace {
int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
constexpr uint8_t hip_channel=0,wheel_channel=1;
class DeviceLock {
public:
    explicit DeviceLock(const std::string& serial) {
        if(serial.empty() || serial.find_first_not_of("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz")!=std::string::npos)
            throw std::invalid_argument("Invalid USB serial identity");
        const auto path="/tmp/jetson-direct-"+serial+".lock";
        fd_=::open(path.c_str(),O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0600);
        if(fd_<0 || flock(fd_,LOCK_EX|LOCK_NB)!=0) {
            if(fd_>=0) ::close(fd_);
            throw std::runtime_error("USB role already owned: "+serial);
        }
    }
    ~DeviceLock(){if(fd_>=0)::close(fd_);}
private:
    int fd_=-1;
};
struct Event {
    enum class Kind { Motor, Imu, Remote } kind=Kind::Motor;
    DmCanFrame motor{};
    ImuSample imu{};
    Dr16Sample remote{};
    int64_t received_ns=0;
};
}
struct LiveDevices::Impl {
    LiveDeviceConfig options;
    DeviceLock can_lock;
    std::string can_address;
    const std::atomic<bool>* stop;
    DmCanReceiver can;
    Serial imu_serial,remote_serial;
    Hi229 imu_decoder;
    Dr16 remote_decoder;
    LiveInput input;
    SpscQueue<Event,2048> events;
    int can_index=-1;
    std::atomic<bool> stopping{false},io_fault{false};
    std::thread worker;
    bool enabling=false;
    Status send_failure=Status::TransportFault;
    explicit Impl(const LiveDeviceConfig& config,const ChassisConfig& chassis,const std::atomic<bool>* stop_flag)
        :options(config),can_lock(config.can_serial),can_address(dual_can_usb_address(config.can_serial)),stop(stop_flag),input(chassis) {
        if(std::filesystem::equivalent(config.imu_device,config.rc_device))throw std::invalid_argument("IMU and RC must use different serial devices");
        std::string error;
        if(!imu_serial.open(config.imu_device,921600,false,error))throw std::runtime_error("IMU: "+error);
        if(!remote_serial.open(config.rc_device,100000,true,error))throw std::runtime_error("DR16: "+error);
        const int count=can.discover(error,DmCanReceiver::DeviceType::Dual);
        if(count!=1)throw std::runtime_error(count<0?error:"This chassis entry requires exactly one dual-channel USB2FDCAN");
        can_index=can.index_for_serial(config.can_serial,error);
        if(can_index<0)throw std::runtime_error(error);
        // Preserve physical settings; reject a misconfigured bus rather than changing it.
        if(!can.start_devices({{can_index,DmCanReceiver::ChannelProfile::Fd1M4M,hip_channel},
            {can_index,DmCanReceiver::ChannelProfile::DjiClassicCompatible,wheel_channel}},error))throw std::runtime_error("Chassis buses: "+error);
        worker=std::thread(&Impl::receive,this);
    }
    ~Impl(){stopping=true;if(worker.joinable())worker.join();}
    void push(const Event& event){if(!events.push(event))io_fault=true;}
    void collect() {
        for(auto& frame:can.take_frames()) {
            if(frame.device_index!=can_index||frame.channel>wheel_channel||
               frame.can_fd!=(frame.channel==hip_channel)) {io_fault=true;continue;}
            // Physical dual channels -> existing logical hip/wheel decoder roles.
            frame.device_index=frame.channel==hip_channel?0:1;
            frame.channel=0;
            Event event{};event.kind=Event::Kind::Motor;event.motor=frame;push(event);
        }
        const auto stats=can.stats();
        if(stats.errors || stats.queue_drops || stats.invalid)io_fault=true;
    }
    void receive() {
        auto identity_check=std::chrono::steady_clock::now();
        try {
            while(!stopping.load()) {
                collect();
                uint8_t bytes[512];std::string error;
                auto count=imu_serial.read(bytes,sizeof(bytes),0,error);
                if(count<0){io_fault=true;return;}
                if(count>0) {
                    const int64_t received=now_ns();
                    imu_decoder.feed(bytes,std::size_t(count),[&](const ImuSample& sample){
                        Event event{};event.kind=Event::Kind::Imu;event.imu=sample;event.received_ns=received;push(event);
                    });
                }
                count=remote_serial.read(bytes,sizeof(bytes),0,error);
                if(count<0){io_fault=true;return;}
                if(count>0) {
                    const int64_t received=now_ns();
                    remote_decoder.feed(bytes,std::size_t(count),[&](const Dr16Sample& sample){
                        Event event{};event.kind=Event::Kind::Remote;event.remote=sample;event.received_ns=received;push(event);
                    });
                }
                if(std::chrono::steady_clock::now()>=identity_check) {
                    if(dual_can_usb_address(options.can_serial)!=can_address){io_fault=true;return;}
                    identity_check=std::chrono::steady_clock::now()+std::chrono::milliseconds(100);
                }
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        }catch(...){io_fault=true;}
    }
};
LiveDevices::LiveDevices(const LiveDeviceConfig& config,const ChassisConfig& chassis,const std::atomic<bool>* stop)
    :impl_(std::make_unique<Impl>(config,chassis,stop)){}
LiveDevices::~LiveDevices()=default;
void LiveDevices::reset_leg_length(float value){impl_->input.reset_leg_length(value);}
bool LiveDevices::failed()const{return impl_->io_fault.load();}
Status LiveDevices::failure_status()const noexcept{return impl_->send_failure;}
uint64_t LiveDevices::received_motor_frames()const{return impl_->input.motor_frames();}
bool LiveDevices::read(int64_t now,ControlInput& result) {
    auto& x=*impl_;
    Event event{};
    for(unsigned n=0;n<2048 && x.events.pop(event);++n) {
        switch(event.kind) {
        case Event::Kind::Motor:x.input.motor(event.motor);break;
        case Event::Kind::Imu:x.input.imu(event.imu,event.received_ns);break;
        case Event::Kind::Remote:x.input.remote(event.remote,event.received_ns);break;
        }
    }
    if(x.io_fault.load()) {x.input.invalidate_transport();x.input.invalidate_remote();x.input.invalidate_imu();}
    // Events can arrive after ControlLoop's tick-start time; use a fresh snapshot time.
    now=std::max(now,now_ns());
    result.feedback=x.input.snapshot(now);
    result.request=x.input.request(now,x.options.rc_verified,x.options.normal_pose_confirmed);
    return true;
}
bool LiveDevices::send(const MotorFrame& frame)noexcept {
    auto& x=*impl_;
    const bool enable=dm_state_frame(frame,0xfc);
    const bool withdrawing=withdrawal_frame(frame);
    if(!withdrawing) {
        if(x.stop&&x.stop->load(std::memory_order_acquire)){x.send_failure=Status::Stopped;return false;}
        x.send_failure=x.io_fault.load()?Status::TransportFault:x.input.output_status(now_ns(),enable);
        if(x.send_failure!=Status::Running)return false;
    }
    x.send_failure=Status::TransportFault;
    if(frame.bus==BusRole::Hips) {
        if(enable && x.io_fault.load())return false;
        if(enable && !x.enabling){x.input.begin_enable(now_ns());x.enabling=true;}
        if(enable)x.input.hip_enable_requested(frame.id,now_ns());
        if(!enable)x.enabling=false;
        if(!withdrawing&&x.stop&&x.stop->load(std::memory_order_acquire)){x.send_failure=Status::Stopped;return false;}
        const bool accepted=x.can.send_frame(x.can_index,frame.id,frame.data,true,true,hip_channel);
        if(!accepted)x.io_fault=true;
        return accepted;
    }
    if(frame.bus!=BusRole::Wheels)return false;
    if(!withdrawing&&x.stop&&x.stop->load(std::memory_order_acquire)){x.send_failure=Status::Stopped;return false;}
    const bool accepted=x.can.send_frame(x.can_index,frame.id,frame.data,false,false,wheel_channel);
    if(!accepted)x.io_fault=true;
    return accepted;
}
}
