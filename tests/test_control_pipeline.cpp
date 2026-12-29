#include "control_coordinator.hpp"
#include "control_server.hpp"
#include "reboot_recovery.hpp"
#include <arpa/inet.h>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstring>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
using namespace control;
using namespace control_protocol;
struct Backend:MotionOps {
    bool marked=false; int sent=0;
    const char* block=nullptr;
    const char* admission_block() const {return block;}
    Snapshot snapshot(std::uint64_t) {Snapshot s;for(int i=0;i<2;++i)s.arms[i].feedback_fresh=s.arms[i].error_free=s.arms[i].button_released=s.arms[i].state_available=s.arms[i].stationary=true;return s;}
    bool drag_observing() const {return true;} bool drag_idle() const{return true;}
    bool begin_marker(){marked=true;return true;} bool complete_marker(){marked=false;return true;}
    bool prepare_position(){return true;} bool position_ready(std::uint64_t){return true;}
    bool healthy(std::uint64_t){return true;} bool validate_target(const double[2][7],std::uint64_t){return true;}
    Submit send_target(const double[2][7],std::uint64_t){++sent;return Submit::Accepted;}
    bool at_target(std::uint64_t){return true;} bool motion_may_have_started() const{return true;} void request_stop(){assert(false);}
    bool stopped_queue_drained(){return true;}
    bool queue_gripper(int,unsigned short,std::uint64_t){return false;}
    GripperResult poll_gripper(int){return GripperResult::Unknown;}
};
static std::string read_line(int fd) {std::string s;char c=0;while(c!='\n'){assert(recv(fd,&c,1,0)==1);s+=c;assert(s.size()<512);}return s;}
static void write_line(int fd,const std::string& s){assert(send(fd,s.data(),s.size(),0)==static_cast<ssize_t>(s.size()));}
int main() {
    {
        reboot_recovery::Gate gate(true,false,MarkerState::PreviousBoot,MarkerState::Missing,
                                  [](const char*) {assert(false);return false;});
        Backend blocked; blocked.block=gate.reason();
        ControlServer server(0); server.start();
        ControlCoordinator coordinator(blocked,[&](const Result& r,std::uint64_t gen) {
            std::string wire; assert(serialize_result(r,wire)); return server.send_result(wire,gen);
        },1000);
        int fd=socket(AF_INET,SOCK_STREAM,0); assert(fd>=0);
        timeval timeout={2,0}; assert(setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout))==0);
        sockaddr_in addr={}; addr.sin_family=AF_INET; addr.sin_port=htons(server.bound_port()); addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        assert(connect(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0);
        const std::string id=read_line(fd).substr(6,32);
        write_line(fd,"BEGIN "+id+"\n");
        std::string line; std::uint64_t gen=0;
        const auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        while(!server.try_pop(line,gen)) {
            assert(std::chrono::steady_clock::now()<limit);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        Command command; assert(parse_command(line,command) && server.matches_session(gen,command.session_id));
        coordinator.request(command,gen,1);
        Result result; assert(parse_result(read_line(fd),result));
        assert(result.session_id==id && result.sequence==0 && result.status==ResultStatus::REJECTED);
        assert(result.reason=="reboot_fence_unverified" && !blocked.marked && blocked.sent==0);
        char extra; assert(recv(fd,&extra,1,MSG_DONTWAIT)==-1 && (errno==EAGAIN || errno==EWOULDBLOCK));
        close(fd); server.stop();
    }
    ControlServer server(0); server.start(); Backend backend; std::atomic<bool> done(false);
    ControlCoordinator coordinator(backend,[&](const Result& r,std::uint64_t g){std::string s;return serialize_result(r,s)&&server.send_result(s,g);},1000);
    std::thread client([&]{
        int fd=socket(AF_INET,SOCK_STREAM,0);assert(fd>=0);timeval t={5,0};assert(setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&t,sizeof(t))==0);sockaddr_in a;std::memset(&a,0,sizeof(a));a.sin_family=AF_INET;a.sin_port=htons(server.bound_port());a.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        assert(connect(fd,reinterpret_cast<sockaddr*>(&a),sizeof(a))==0);
        std::string hello=read_line(fd); assert(hello.substr(0,6)=="HELLO "); std::string id=hello.substr(6,32);
        write_line(fd,"BEGIN "+id+"\n"); Result r; assert(parse_result(read_line(fd),r)&&r.status==ResultStatus::ACCEPTED);
        write_line(fd,"TARGET "+id+" 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n"); assert(parse_result(read_line(fd),r)&&r.sequence==1&&r.status==ResultStatus::ACCEPTED);
        write_line(fd,"END "+id+" 2\n"); assert(parse_result(read_line(fd),r)&&r.sequence==2&&r.status==ResultStatus::COMPLETED);
        close(fd);done=true;
    });
    std::uint64_t now=1;
    while(!done && now<5000) {
        std::uint64_t generation=0;
        if(server.take_disconnect(generation)) coordinator.disconnect(generation);
        std::string line;
        if(server.try_pop(line,generation)) {Command command;assert(parse_command(line,command));assert(server.matches_session(generation,command.session_id));coordinator.request(command,generation,now);}
        coordinator.tick(now++);std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    client.join();assert(done && backend.sent==1 && !backend.marked);server.stop();
}
