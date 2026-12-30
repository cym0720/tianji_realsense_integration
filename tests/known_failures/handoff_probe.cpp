#define main upstream_pipeline_main
#include "tests/test_control_pipeline.cpp"
#undef main
#include <iostream>
struct SlowCleanup : DragBackend {
    std::function<void()> during;
    bool complete_session() override { if(during) during(); return DragBackend::complete_session(); }
};
int run_probe(int variant) {
    ControlArbiter arbiter; SlowCleanup physical; Backend motion;
    std::ostringstream log; drag_svc::Options options;
    options.gather_ms=0; options.precheck_gap_ms=0;
    drag_svc::DragService drag(arbiter,physical,log,options);
    drag.set_clock(monotonic_ms);
    ControlServer server(0); server.start();
    ControlCoordinator coordinator(arbiter,motion,[&](const Result& r,std::uint64_t g){std::string line;return serialize_result(r,line)&&server.send_result(line,g);},6000);
    int fd=socket(AF_INET,SOCK_STREAM,0); assert(fd>=0);
    timeval timeout={2,0}; assert(setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout))==0);
    sockaddr_in addr={}; addr.sin_family=AF_INET; addr.sin_port=htons(server.bound_port()); addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    assert(connect(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0);
    const std::string id=read_line(fd).substr(6,32),begin="BEGIN "+id+"\n";
    auto pump=[&] { const auto now=monotonic_ms(); physical.feed(drag,now); drag.tick(now); };
    physical.samples[0].button=1; physical.feed(drag,monotonic_ms()); drag.on_passive(0,tianji_passive::PRESSED,monotonic_ms());for(int i=0;i<24 && drag.phase()!=drag_svc::ACTIVE;++i)pump();assert(drag.dragging(0));
    physical.samples[1].vel_max=1; physical.samples[0].button=0;physical.feed(drag,monotonic_ms());drag.on_passive(0,tianji_passive::RELEASED,monotonic_ms());for(int i=0;i<24 && drag.phase()!=drag_svc::OBSERVE;++i)pump();
    assert(arbiter.state()==State::DragHandoff && physical.marked && !physical.linked);
    if(variant==0) { write_line(fd,begin); usleep(15000); }
    if(variant==2) { write_line(fd,begin.substr(0,begin.size()-1));usleep(15000); }
    std::string pending; uint64_t gen=0,rx=0,release=0;
    physical.during=[&]{
        assert(arbiter.state()==State::DragHandoff && physical.marked);
        if(variant==1){usleep(4000);write_line(fd,begin);}
        if(variant==4) {usleep(4000);write_line(fd,begin);usleep(15000);return;}
        if(variant==1 || variant==0){
            auto until=monotonic_ms()+80;
            while(!server.try_pop(pending,gen,&rx)) {assert(monotonic_ms()<until);usleep(250);}
            assert(pending==begin && server.matches_session(gen,id) && arbiter.state()==State::DragHandoff);
            usleep(3000);
        }
    };
    physical.samples[1].vel_max=0;physical.feed(drag,monotonic_ms());auto start=monotonic_ms();drag.tick(start);release=monotonic_ms();assert(arbiter.state()==State::Idle && !physical.marked);
    if(!pending.empty()){
        Command cmd;assert(parse_command(pending,cmd));assert(monotonic_ms()-rx<100);coordinator.request(cmd,gen,monotonic_ms(),rx);
    } else if(variant!=4) {usleep(4000);write_line(fd,variant==2?"\n":begin);}
    auto until=monotonic_ms()+500;pollfd readable={fd,POLLIN,0};
    while(poll(&readable,1,0)==0){assert(monotonic_ms()<until);dispatch_control(server,coordinator,monotonic_ms,log);coordinator.tick(monotonic_ms());usleep(500);}
    Result r;assert(parse_result(read_line(fd),r));const bool accepted=r.status==ResultStatus::ACCEPTED;
    std::cout<<"case="<<variant<<" tick_start="<<start<<" dequeued_rx_ms="<<rx<<" idle_seen="<<release<<" result="<<(accepted?"ACCEPTED":"REJECTED")<<" reason="<<r.reason<<" preparations="<<motion.preparations<<" move_marker="<<motion.marked<<" targets="<<motion.sent<<std::endl;
    close(fd);server.stop();return accepted!=(variant==3);
}
int main(){int fails=0;for(int i=0;i<5;++i)fails+=run_probe(i);std::cout<<"unexpected="<<fails<<std::endl;return fails?1:0;}
