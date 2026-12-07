// Real LiveDevices + receiver + LiveInput + MotorOutput. Only external SDK,
// USB identity and serial transport are stand-ins; no real device is opened.
#include "io/live_devices.hpp"
#include "io/can/usb_identity.hpp"
#include "runtime/motor_frame_kind.hpp"
#include "serial.hpp"
#include <dmcan.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>
#include <unistd.h>
using namespace direct;
using namespace direct::control;
struct dmcan_context{};
struct dmcan_device_handle{};
namespace mock {
struct Sent{MotorFrame frame;unsigned channel;bool fd,brs,after_stop;};
dmcan_context context;dmcan_device_handle device;
dev_recv_callback callback=nullptr;
std::mutex mutex;
std::array<std::vector<uint8_t>,2> serial;
std::vector<Sent> sent;
std::atomic<unsigned> address{1};
std::atomic<bool> serial_failure{false};
bool fail_next=false,stop_next=false;
unsigned opens=0,enabled=0,tick=0;
unsigned delay_next_ms=0;
int device_count=1;
std::atomic<bool>* stop=nullptr;
std::string name;
std::array<std::string,2> paths;
void check(bool ok,const char* what){if(!ok)throw std::runtime_error(what);}
int64_t now(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
void bytes(unsigned port,const std::vector<uint8_t>& value){std::lock_guard<std::mutex> l(mutex);serial[port].insert(serial[port].end(),value.begin(),value.end());}
uint16_t crc(const uint8_t*p,std::size_t n,uint16_t value=0){while(n--){value^=uint16_t(*p++)<<8;for(unsigned b=0;b<8;++b)value=uint16_t(value&0x8000?(value<<1)^0x1021:value<<1);}return value;}
void imu(){std::vector<uint8_t> p(82);p[0]=0x5a;p[1]=0xa5;p[2]=76;p[6]=0x91;
    const uint32_t sensor=++tick;std::memcpy(p.data()+14,&sensor,4);float one=1;std::memcpy(p.data()+26,&one,4);std::memcpy(p.data()+66,&one,4);
    const auto sum=crc(p.data()+6,76,crc(p.data(),4));p[4]=uint8_t(sum);p[5]=uint8_t(sum>>8);bytes(0,p);}
void remote(bool engaged){std::vector<uint8_t> p(54);for(unsigned f=0;f<3;++f){auto*b=p.data()+f*18;uint64_t channels=0;
    for(unsigned c=0;c<4;++c)channels|=uint64_t(1024)<<(c*11);
    for(unsigned j=0;j<6;++j)b[j]=uint8_t(channels>>(j*8));
    b[5]|=uint8_t((engaged?3:2)<<6|3<<4);b[17]=4;}bytes(1,p);}
void motor(unsigned logical,unsigned state=1,bool wrong_format=false){usb_rx_frame_t raw{};raw.head.channel=logical<4?0:1;
    raw.head.can_id=logical<4?ChassisCalibration::hip_feedback_id[logical]:ChassisCalibration::wheel_feedback_id[logical-4];
    raw.head.dlc=8;raw.head.canfd=(logical<4)^wrong_format;raw.head.brs=raw.head.canfd;
    if(logical<4){raw.payload[0]=uint8_t(state<<4|ChassisCalibration::hip_control_id[logical]);raw.payload[1]=0x7f;raw.payload[2]=0xff;raw.payload[3]=0x7f;raw.payload[4]=0xf7;raw.payload[5]=0xff;raw.payload[6]=25;raw.payload[7]=25;}
    else{raw.payload[0]=0x10;raw.payload[6]=25;}
    callback(&device,&raw);
}
void all(bool engaged=true,int omit=-1){if(omit!=0)imu();if(omit!=1)remote(engaged);if(omit!=2)for(unsigned i=0;i<4;++i)motor(i);if(omit!=3)for(unsigned i=4;i<6;++i)motor(i);}
template<class Predicate> ControlInput wait(LiveDevices& devices,Predicate predicate){
    const auto limit=std::chrono::steady_clock::now()+std::chrono::milliseconds(350);ControlInput input;
    do{devices.read(now(),input);if(predicate(input))return input;std::this_thread::sleep_for(std::chrono::milliseconds(1));}while(std::chrono::steady_clock::now()<limit);
    throw std::runtime_error("Timed out waiting for mock I/O worker");
}
MotorFrame enable(unsigned i=0){MotorFrame frame;frame.id=ChassisCalibration::hip_control_id[i];frame.data.fill(255);frame.data[7]=252;return frame;}
TorqueCommand torque(){TorqueCommand command;command.valid=true;command.hips.fill(0.1f);command.wheels.fill(0.1f);return command;}
struct Fixture{
    std::atomic<bool> stopping{false};LiveDeviceConfig config;std::unique_ptr<LiveDevices> devices;
    Fixture(){
        callback=nullptr;sent.clear();opens=0;enabled=0;device_count=1;address=1;serial_failure=false;fail_next=false;stop_next=false;delay_next_ms=0;stop=&stopping;
        name="DualLiveTest"+std::to_string(getpid());config.can_serial=name;
        for(unsigned i=0;i<2;++i){paths[i]="/tmp/"+name+(i==0?"imu":"rc");std::ofstream f(paths[i]);}
        config.imu_device=paths[0];config.rc_device=paths[1];config.rc_verified=true;config.normal_pose_confirmed=true;
        devices=std::make_unique<LiveDevices>(config,ChassisConfig{},&stopping);
    }
    ~Fixture(){devices.reset();for(const auto&p:paths)std::filesystem::remove(p);}
    ControlInput fresh(){imu();remote(false);wait(*devices,[](const ControlInput&i){return i.feedback.imu_valid&&i.feedback.remote_valid;});
        const auto before=now();all(true);return wait(*devices,[&](const ControlInput&i){return i.feedback.remote_received_ns>=before&&i.request.operator_enabled&&i.feedback.motors_valid;});}
};
}
namespace direct {
Serial::~Serial(){close();}
void Serial::close(){fd_=-1;}
bool Serial::open(const std::string& path,unsigned baud,bool parity,std::string&){
    fd_=path==mock::paths[0]?0:1;mock::check(baud==(fd_==0?921600u:100000u)&&parity==(fd_==1),"serial contracts changed");
    std::lock_guard<std::mutex> l(mock::mutex);mock::serial[unsigned(fd_)].clear();return true;
}
long Serial::read(uint8_t* data,std::size_t capacity,int,std::string&){
    if(mock::serial_failure.load())return -1;
    std::lock_guard<std::mutex> l(mock::mutex);auto&q=mock::serial[unsigned(fd_)];auto size=std::min(capacity,q.size());
    std::copy_n(q.begin(),size,data);q.erase(q.begin(),q.begin()+size);return long(size);
}
}
namespace direct::control {std::string dual_can_usb_address(const std::string& serial){mock::check(serial==mock::name,"wrong USB serial");return "1:"+std::to_string(mock::address.load());}}
extern "C" {
void dmcan_context_create(dmcan_context**p){*p=&mock::context;}
void dmcan_context_destroy(dmcan_context*){}
int dmcan_find_devices_with_type(dmcan_context*,dmcan_device_type_t type){mock::check(type==USB2CANFD_DUAL,"not dual discovery");return mock::device_count;}
void dmcan_show_all_devices(dmcan_context*){std::cout<<"Device index:0 Device Type:1 S/N:"<<mock::name<<'\n';}
bool dmcan_device_get(dmcan_context*,dmcan_device_handle**p,int index){*p=&mock::device;return index==0;}
bool dmcan_device_open(dmcan_device_handle*){++mock::opens;return true;}
void dmcan_device_hook_recv_callback(dmcan_device_handle*,dev_recv_callback callback){mock::callback=callback;}
void dmcan_device_hook_err_callback(dmcan_device_handle*,dev_err_callback){}
bool dmcan_device_get_channel_baudrate(dmcan_device_handle*,uint8_t channel,dmcan_channel_can_info_t*p){p->channel=channel;p->canfd=true;p->can_baudrate=1000000;p->canfd_baudrate=4000000;return true;}
bool dmcan_device_enable_channel(dmcan_device_handle*,uint8_t channel){mock::enabled|=1u<<channel;return true;}
bool dmcan_device_send_can(dmcan_device_handle*,uint8_t channel,uint32_t id,bool fd,bool ext,bool rtr,bool brs,uint8_t size,uint8_t*data){
    if(size!=8||ext||rtr)return false;
    MotorFrame f;f.bus=channel==0?BusRole::Hips:BusRole::Wheels;f.id=id;std::copy_n(data,8,f.data.begin());
    mock::sent.push_back({f,channel,fd,brs,mock::stop->load()});if(mock::stop_next){mock::stop_next=false;*mock::stop=true;}
    if(mock::delay_next_ms){const auto delay=mock::delay_next_ms;mock::delay_next_ms=0;std::this_thread::sleep_for(std::chrono::milliseconds(delay));}
    const bool result=!mock::fail_next;mock::fail_next=false;return result;
}
}
namespace {
using namespace mock;
void routing_and_enable(){Fixture f;check(opens==1&&enabled==3,"dual device must open once and activate both channels");f.fresh();
    bool locked=false;try{LiveDevices second(f.config);}catch(...){locked=true;}check(locked&&opens==1,"same serial must have one owner");
    for(unsigned i=0;i<4;++i)motor(i);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    TickResult arm;arm.enable_requested=true;MotorOutput output;
    const auto enabled_record=output.apply(arm,*f.devices,&f.stopping);check(enabled_record.enable_accepted==4,"four enables must route to FD");
    auto old=wait(*f.devices,[](const ControlInput&){return true;});check(!old.feedback.hips_enabled,"pre-request callbacks confirmed enable");
    check(!f.devices->send(MotorOutput::encode(torque())[0]),"output allowed before enable feedback");
    for(unsigned i=0;i<4;++i)motor(i,0);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    auto disabled=wait(*f.devices,[](const ControlInput&){return true;});check(!disabled.feedback.hips_enabled,"disabled state confirmed enable");
    for(unsigned i=0;i<4;++i)motor(i,1);
    wait(*f.devices,[](const ControlInput&i){return i.feedback.hips_enabled;});
    TickResult run;run.dispatch=true;run.permit=true;run.candidate=torque();auto record=output.apply(run,*f.devices,&f.stopping);
    check(record.accepted[4],"logical wheel feedback failed after channel mapping");
    for(const auto&s:sent)check(s.fd==(s.channel==0)&&s.brs==(s.channel==0),"role-specific CAN frame format wrong");
    check(sent.back().channel==1&&sent.back().frame.id==0x200,"wheel output used wrong channel");
}
void deadlines(){for(int source=0;source<4;++source){Fixture f;f.fresh();std::this_thread::sleep_for(std::chrono::milliseconds(205));
    all(true,source);std::this_thread::sleep_for(std::chrono::milliseconds(4));auto input=wait(*f.devices,[](const ControlInput&){return true;});(void)input;
    check(!f.devices->send(MotorOutput::encode(torque())[0]),"stale input reached SDK");
    const Status expected[]={Status::ImuTimeout,Status::RemoteTimeout,Status::DmTimeout,Status::DjiTimeout};
    check(f.devices->failure_status()==expected[source],"wrong final-send timeout reason");
}}
void fault_and_stop(){
    {Fixture f;f.fresh();MotorOutput output;TickResult run;run.dispatch=true;run.permit=true;run.candidate=torque();fail_next=true;
     auto result=output.apply(run,*f.devices,&f.stopping);check(result.fault_latched&&!result.attempted[1]&&result.disable_attempts==4,"send failure did not abort/withdraw");
     all(true);std::this_thread::sleep_for(std::chrono::milliseconds(4));auto input=wait(*f.devices,[](const ControlInput&i){return i.feedback.transport_fault;});(void)input;
     check(!f.devices->send(MotorOutput::encode(torque())[0]),"send fault recovered automatically");}
    {Fixture f;f.fresh();f.stopping=true;const auto before=sent.size();check(!f.devices->send(enable())&&!f.devices->send(MotorOutput::encode(torque())[0])&&sent.size()==before,"stop reached SDK");
     auto disable=enable();disable.data[7]=253;check(f.devices->send(disable),"stop blocked withdrawal");}
    {Fixture f;f.fresh();MotorOutput output;TickResult run;run.dispatch=true;run.permit=true;run.candidate=torque();stop_next=true;
     const auto result=output.apply(run,*f.devices,&f.stopping);check(result.interrupted&&!result.attempted[1],"mid-batch stop did not abort");
     for(const auto&s:sent)check(!s.after_stop||withdrawal_frame(s.frame),"non-withdrawal after stop");}
    {Fixture f;f.fresh();motor(0,1,true);wait(*f.devices,[](const ControlInput&i){return i.feedback.transport_fault;});all(true);
     check(f.devices->failed()&&!f.devices->send(enable()),"wrong CAN format recovered automatically");}
    {Fixture f;f.fresh();address=2;wait(*f.devices,[](const ControlInput&i){return i.feedback.transport_fault;});address=1;all(true);
     check(f.devices->failed()&&!f.devices->send(enable()),"USB reconnection auto-resumed");}
    {Fixture f;f.fresh();serial_failure=true;wait(*f.devices,[](const ControlInput&i){return i.feedback.transport_fault;});serial_failure=false;all(true);
     check(f.devices->failed()&&!f.devices->send(enable()),"serial recovery auto-resumed");}
    {Fixture f;f.fresh();MotorOutput output;TickResult run;run.dispatch=true;run.permit=true;run.candidate=torque();delay_next_ms=205;
     const auto result=output.apply(run,*f.devices,&f.stopping);
     check(result.fault_latched&&result.fault_status==Status::RemoteTimeout&&result.attempted[1]&&!result.accepted[1]&&!result.attempted[2],
           "SDK delay beyond 200ms must stop the remaining batch at final send boundary");
     check(result.zero_attempts==5&&result.disable_attempts==4,"late batch must withdraw all roles");
     for(unsigned i=1;i<sent.size();++i)check(withdrawal_frame(sent[i].frame),"nonzero after delayed SDK submission");}
    {Fixture f;f.fresh();MotorOutput output;TickResult arm;arm.enable_requested=true;stop_next=true;
     const auto result=output.apply(arm,*f.devices,&f.stopping);
     check(result.interrupted&&result.enable_attempts==1&&result.disable_attempts==4,"stop during real-device enable path must abort remaining enables");
     for(const auto&s:sent)check(!s.after_stop||withdrawal_frame(s.frame),"enable or torque after stop during arming");}
    {Fixture f;f.fresh();motor(0,8);std::this_thread::sleep_for(std::chrono::milliseconds(105));motor(0,8);motor(0,1);all(true);
     wait(*f.devices,[](const ControlInput&i){return i.feedback.hip_fault_confirmed;});
     const auto before=sent.size();check(!f.devices->send(enable())&&f.devices->failure_status()==Status::MotorFault&&sent.size()==before,
          "coalesced confirmed motor fault reached SDK after healthy feedback");}
}
}
int main(){try{routing_and_enable();deadlines();fault_and_stop();std::cout<<"PASS actual dual LiveDevices routing, enable barriers, four 200ms deadlines, send failure, stop and non-recovering USB/serial/protocol faults\n";}
catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
