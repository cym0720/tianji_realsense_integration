#include "control_coordinator.hpp"
#include "control_dispatch.hpp"
#include "control_server.hpp"
#include "drag_service.hpp"
#include "reboot_recovery.hpp"
#include "service_runtime.hpp"
#include <fstream>
#include <arpa/inet.h>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstring>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
using namespace control;
using namespace control_protocol;
struct Backend:MotionOps {
    bool marked=false; int sent=0, snapshots=0, preparations=0;
    bool buttons_released=true;
    const char* block=nullptr;
    const char* admission_block() const {return block;}
    Snapshot snapshot(std::uint64_t) {++snapshots;Snapshot s;for(int i=0;i<2;++i){s.arms[i].feedback_fresh=s.arms[i].error_free=s.arms[i].state_available=s.arms[i].stationary=true;s.arms[i].button_released=buttons_released;}return s;}
    bool begin_marker(){marked=true;return true;} bool complete_marker(){marked=false;return true;}
    bool prepare_position(){++preparations;return true;} bool position_ready(std::uint64_t){return true;}
    bool healthy(std::uint64_t){return true;} bool validate_target(const double[2][7],std::uint64_t){return true;}
    Submit send_target(const double[2][7],std::uint64_t){++sent;return Submit::Accepted;}
    bool at_target(std::uint64_t){return true;} bool motion_may_have_started() const{return true;} void request_stop(){assert(false);}
    bool stopped_queue_drained(){return true;}
    bool queue_gripper(int,unsigned short,std::uint64_t){return false;}
    GripperResult poll_gripper(int){return GripperResult::Unknown;}
};
static std::string read_line(int fd) {std::string s;char c=0;while(c!='\n'){assert(recv(fd,&c,1,0)==1);s+=c;assert(s.size()<512);}return s;}
static void write_line(int fd,const std::string& s){assert(send(fd,s.data(),s.size(),0)==static_cast<ssize_t>(s.size()));}

namespace {
struct DragBackend : drag_svc::DragArmOps {
    bool marked=false, linked=false;
    int writes=0;
    tianji_passive::ArmSample samples[2] = {};
    bool begin_session() { assert(!marked); return marked=true; }
    bool complete_session() { assert(marked && !linked); marked=false; return true; }
    bool link() { assert(marked && !linked); return linked=true; }
    bool release() { assert(linked); linked=false; return true; }
    bool send_position(int arm) { assert(linked); ++writes; samples[arm].mode=1; return true; }
    bool send_mode(int arm) { assert(linked); ++writes; samples[arm].mode=3; samples[arm].imp=1; return true; }
    bool send_drag_on(int arm) { assert(linked); ++writes; samples[arm].drag=1; return true; }
    bool send_drag_off(int arm) { assert(linked); ++writes; samples[arm].drag=0; return true; }
    bool send_idle(int arm) { assert(linked); ++writes; samples[arm].mode=0; return true; }
    void feed(drag_svc::DragService& drag, std::uint64_t now) {
        for (int i=0; i<2; ++i) { ++samples[i].serial; drag.on_passive_sample(i,samples[i],now); }
    }
};

std::uint64_t monotonic_ms() {
    timespec t = {};
    assert(clock_gettime(CLOCK_MONOTONIC,&t)==0);
    return std::uint64_t(t.tv_sec)*1000+t.tv_nsec/1000000;
}

// R04: inject a fatal read on the first poll after link with unchanged
// production timings. Neither a transient nor persistent error may allow
// a business write using the cached precheck samples.
void test_passive_read_failure_during_entry(int arm, bool persistent) {
    struct FencedBackend : DragBackend {
        drag_svc::DragService* service = nullptr;
        ControlArbiter* arb = nullptr;
        std::uint64_t epoch = 0;
        bool fatal = false;
        unsigned writes_after_error = 0;
        bool link() override { epoch = arb->drag_write_epoch(); return DragBackend::link(); }
        bool permit(int side) {
            const bool allowed = epoch && epoch == arb->drag_write_epoch() &&
                                 service->permits_write(side, true, monotonic_ms());
            if (fatal && allowed) ++writes_after_error;
            return allowed;
        }
        bool send_position(int side) override { return permit(side) && DragBackend::send_position(side); }
        bool send_mode(int side) override { return permit(side) && DragBackend::send_mode(side); }
        bool send_drag_on(int side) override { return permit(side) && DragBackend::send_drag_on(side); }
    } physical;
    ControlArbiter arbiter;
    std::ostringstream log;
    drag_svc::DragService drag(arbiter, physical, log, drag_svc::Options());
    physical.service = &drag;
    physical.arb = &arbiter;
    RuntimeHooks hooks;
    hooks.clock = monotonic_ms;
    hooks.passive_source_failed = [&] { drag.passive_source_failed(); };
    hooks.stopping = [] { return false; };
    hooks.control_available = [] { return false; };
    hooks.read_capabilities = [](std::uint64_t) { return ServiceCapabilities(); };
    bool press = true;
    hooks.poll_passive = [&](int timeout, bool) {
        if ((physical.linked && !physical.fatal) || (persistent && physical.fatal)) {
            physical.fatal = true;
            return -1;
        }
        if (timeout) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const auto now = monotonic_ms();
        physical.feed(drag, now);
        if (press) { press = false; drag.on_passive(arm, tianji_passive::PRESSED, now); }
        return 0;
    };
    physical.samples[arm].button = 1;
    hooks.recover_startup = hooks.tick_grippers = [](std::uint64_t) {};
    hooks.tick_drag = [&](std::uint64_t now) { drag.tick(now); };
    hooks.shutdown_control = hooks.stop_control = [] {};
    hooks.shutdown_drag = [&](std::uint64_t now) { drag.shutdown(now); };
    hooks.release_sdk = [] { return true; };
    ServiceRuntime runtime(hooks);
    const int result = runtime.run(900);
    assert(physical.fatal);
    assert(physical.writes_after_error == 0 && physical.writes == 0);
    assert(result == 1 && !runtime.capabilities().passive_source);
    assert(physical.marked && arbiter.state() == State::FaultLatched);
}

void test_activation_precheck_yields_to_owner() {
    ControlArbiter arbiter;
    DragBackend physical;
    std::ostringstream log;
    const drag_svc::Options opt;
    drag_svc::DragService drag(arbiter, physical, log, opt);
    RuntimeHooks hooks;
    hooks.clock = monotonic_ms;
    hooks.stopping = [&] { return drag.phase() == drag_svc::ACTIVE; };
    hooks.control_available = [] { return false; };
    bool press = true;
    unsigned owner_polls_prelink = 0, owner_polls_after_link = 0;
    std::uint64_t first_prelink = 0, last_prelink = 0;
    hooks.poll_passive = [&](int timeout, bool) {
        if (timeout) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        const auto now = monotonic_ms();
        if (timeout && drag.phase() == drag_svc::ACTIVATING) {
            if (!physical.linked) {
                assert(physical.writes == 0);
                if (!owner_polls_prelink++) first_prelink = now;
                last_prelink = now;
            } else if (physical.writes == 0) ++owner_polls_after_link;
        }
        physical.feed(drag, now);
        if (press) { press = false; drag.on_passive(0, tianji_passive::PRESSED, now); }
        return 0;
    };
    physical.samples[0].button = 1;
    hooks.recover_startup = hooks.tick_grippers = [](std::uint64_t) {};
    hooks.tick_drag = [&](std::uint64_t now) { drag.tick(now); };
    hooks.shutdown_control = hooks.stop_control = [] {};
    hooks.shutdown_drag = [&](std::uint64_t now) { drag.shutdown(now); };
    hooks.release_sdk = [] { return true; };
    ServiceRuntime runtime(hooks);
    assert(runtime.run(2000) == 0 && physical.writes == 3);
    assert(owner_polls_prelink > 2 && last_prelink - first_prelink >= opt.precheck_gap_ms - 50);
    assert(owner_polls_after_link >= 1);
}

void test_recovery_requires_new_session() {
    ControlArbiter arbiter;
    Backend backend;
    backend.block="reboot_fence_unverified";
    ControlServer server(0); server.start();
    std::ostringstream log;
    ControlCoordinator coordinator(arbiter,backend,[&](const Result& r,std::uint64_t g){
        std::string line; return serialize_result(r,line) && server.send_result(line,g);
    },1000);
    const auto connect_client=[&] {
        int fd=socket(AF_INET,SOCK_STREAM,0); assert(fd>=0);
        timeval timeout={2,0}; assert(setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout))==0);
        sockaddr_in addr={}; addr.sin_family=AF_INET; addr.sin_port=htons(server.bound_port()); addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        assert(connect(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0);
        return fd;
    };
    const auto dispatch=[&] { dispatch_control(server,coordinator,monotonic_ms,log); };
    for (bool partial : {true, false}) {
        const int old_fd=connect_client();
        const std::string old_id=read_line(old_fd).substr(6,32);
        const std::string begin="BEGIN "+old_id+"\n";
        // Neither unfinished input nor a full request on an old token can
        // acquire control, regardless of how far the I/O thread got.
        write_line(old_fd,partial?begin.substr(0,begin.size()-1):begin);
        server.revoke_current_session();
        backend.block=nullptr;
        const std::string tail=partial?"\n"+begin:begin;
        (void)send(old_fd,tail.data(),tail.size(),MSG_NOSIGNAL);
        const auto deadline=monotonic_ms()+1000;
        pollfd p={old_fd,POLLIN,0};
        while (poll(&p,1,0)==0) {
            assert(monotonic_ms()<deadline);
            dispatch();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        assert(!backend.marked && backend.preparations==0 && backend.sent==0);
        char c=0; assert(recv(old_fd,&c,1,0)<=0);
        close(old_fd); dispatch(); backend.block="reboot_fence_unverified";
    }
    backend.block=nullptr;
    const int fd=connect_client();
    const std::string id=read_line(fd).substr(6,32);
    write_line(fd,"BEGIN "+id+"\n");
    const auto deadline=monotonic_ms()+1000;
    pollfd p={fd,POLLIN,0};
    while (poll(&p,1,0)==0) {
        assert(monotonic_ms()<deadline);
        dispatch(); coordinator.tick(monotonic_ms());
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    Result result; assert(parse_result(read_line(fd),result) && result.status==ResultStatus::ACCEPTED);
    assert(result.session_id==id && backend.preparations==1 && backend.sent==0);
    close(fd); server.stop();
}

// Real loopback socket, protocol codec, owner dispatch and disconnection path.
void test_pre_target_stop(bool cancel) {
    struct Stopping : Backend {
        int stops=0;
        void request_stop() override { ++stops; }
        Snapshot snapshot(std::uint64_t t) override {
            auto s=Backend::snapshot(t);
            for (auto& a:s.arms) { a.mode=0; a.sdk_serial=a.passive_serial=snapshots; }
            return s;
        }
    } ops;
    ControlServer server(0); server.start(); ControlArbiter arbiter; std::ostringstream log;
    ControlCoordinator c(arbiter,ops,[&](const Result& r,std::uint64_t g){
        std::string line; return serialize_result(r,line) && server.send_result(line,g);
    },2500,&log);
    int fd=socket(AF_INET,SOCK_STREAM,0); assert(fd>=0);
    sockaddr_in addr={}; addr.sin_family=AF_INET; addr.sin_port=htons(server.bound_port()); addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    assert(connect(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0);
    timeval timeout={3,0}; assert(setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout))==0);
    const std::string id=read_line(fd).substr(6,32);
    const auto deadline=monotonic_ms()+3000;
    auto step=[&]{
        assert(monotonic_ms()<deadline);
        dispatch_control(server,c,monotonic_ms,log); c.tick(monotonic_ms());
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };
    write_line(fd,"BEGIN "+id+"\n");
    pollfd p={fd,POLLIN,0}; while(poll(&p,1,0)==0) step();
    Result r; assert(parse_result(read_line(fd),r) && r.status==ResultStatus::ACCEPTED);
    if(cancel) write_line(fd,"CANCEL "+id+" 1\n"); else close(fd);
    while(!ops.stops) step();
    assert(ops.marked && !c.drag_allowed());
    while(!c.drag_allowed()) step();
    assert(ops.sent==0 && ops.stops==1 && !ops.marked);
    if(cancel) {
        assert(parse_result(read_line(fd),r) && r.status==ResultStatus::COMPLETED &&
               r.reason=="cancelled_before_target" && r.sequence==1 && r.session_id==id);
        close(fd);
    }
    server.stop();
}

void test_shared_ownership(int arm, bool both) {
    ScheduleTrace drag_trace(4096);
    ControlArbiter arbiter;
    DragBackend physical;
    std::ostringstream log;
    drag_svc::Options options;
    options.gather_ms=0;
    options.precheck_gap_ms=0;
    drag_svc::DragService drag(arbiter,physical,log,options);
    drag.set_clock(monotonic_ms);
    drag.set_trace(&drag_trace);
    Backend motion;
    ControlServer server(0); server.start();
    ControlCoordinator coordinator(arbiter,motion,[&](const Result& r,std::uint64_t g){
        std::string line; return serialize_result(r,line) && server.send_result(line,g);
    },1000);
    const auto dispatch=[&]{dispatch_control(server,coordinator,monotonic_ms,log);};
    int fd=socket(AF_INET,SOCK_STREAM,0); assert(fd>=0);
    timeval timeout={2,0}; assert(setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout))==0);
    sockaddr_in addr={}; addr.sin_family=AF_INET; addr.sin_port=htons(server.bound_port()); addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    assert(connect(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0);
    const std::string id=read_line(fd).substr(6,32);
    const auto send_begin=[&]{write_line(fd,"BEGIN "+id+"\n");};
    const auto exchange_result=[&](bool tick_motion){
        pollfd readable={fd,POLLIN,0};
        const auto deadline=monotonic_ms()+1000;
        while (poll(&readable,1,0)==0) {
            assert(monotonic_ms()<deadline);
            dispatch();
            if (tick_motion) coordinator.tick(monotonic_ms());
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        Result r; assert(parse_result(read_line(fd),r) && r.session_id==id); return r;
    };
    const auto expect_busy=[&]{
        send_begin(); Result r=exchange_result(false);
        assert(r.sequence==0 && r.status==ResultStatus::REJECTED && r.reason=="drag_or_motion_busy");
        assert(motion.snapshots==0 && motion.preparations==0 && !motion.marked && motion.sent==0);
    };
    const auto set_button=[&](int side,bool pressed){
        physical.samples[side].button=pressed;
        motion.buttons_released=!physical.samples[0].button && !physical.samples[1].button;
        const auto now=monotonic_ms(); physical.feed(drag,now);
        drag.on_passive(side,pressed?tianji_passive::PRESSED:tianji_passive::RELEASED,now);
    };
    set_button(arm,true);
    if (both) set_button(1-arm,true);
    assert(arbiter.state()==State::Drag && drag.phase()==drag_svc::GATHER);
    expect_busy();
    bool rejected_in_entry=false, rejected_in_exit=false;
    const auto tick_drag = [&] {
        const auto now = monotonic_ms();
        physical.feed(drag,now);
        if (drag.phase()==drag_svc::ACTIVATING && !rejected_in_entry) {
            rejected_in_entry=true; expect_busy();
        }
        if (drag.arm_state(arm)==drag_svc::ARM_EXIT_PENDING && !rejected_in_exit) {
            rejected_in_exit=true; expect_busy();
        }
        drag.tick(monotonic_ms());
    };
    for (int k=0; k<24 && drag.phase()!=drag_svc::ACTIVE; ++k) tick_drag();
    assert(rejected_in_entry && drag.dragging(arm) && drag.dragging(1-arm)==both);
    expect_busy();
    // An uninvolved arm still participates in the dual-arm release proof.
    if (!both) physical.samples[1-arm].vel_max=1;
    set_button(arm,false);
    if (both) set_button(1-arm,false);
    const auto received_before_handoff=monotonic_ms();
    for (int k=0; k<24 && drag.phase()!=drag_svc::OBSERVE; ++k) tick_drag();
    const int drag_writes=physical.writes;
    assert(rejected_in_exit && drag_writes==(both?10:5));
    if (!both) {
        assert(arbiter.state()==State::DragHandoff && physical.marked && !physical.linked);
        expect_busy();
        set_button(1-arm,true);
        physical.samples[1-arm].vel_max=0;
        physical.feed(drag,monotonic_ms());
        drag.tick(monotonic_ms());
        assert(arbiter.state()==State::DragHandoff && physical.marked);
        set_button(1-arm,false);
        drag.tick(monotonic_ms());
    }
    assert(arbiter.state()==State::Idle && !physical.marked && physical.writes==drag_writes);
    const auto prior_rejections=arbiter.rejected_button_events();

    // A BEGIN received before handoff cannot be replayed after it, even if
    // it was not drained in time. This uses the same coordinator as TCP.
    Command old; old.kind=CommandKind::BEGIN; old.session_id=id;
    coordinator.request(old,1,monotonic_ms(),received_before_handoff);
    const Result stale=exchange_result(false);
    assert(stale.status==ResultStatus::REJECTED && stale.reason=="drag_or_motion_busy");
    assert(motion.preparations==0 && !motion.marked);
    // Production rejects within the release millisecond as well.
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    send_begin();
    assert(exchange_result(true).status==ResultStatus::ACCEPTED);
    assert(motion.marked && motion.preparations==1 && arbiter.state()==State::Motion);
    set_button(1-arm,true);
    drag.tick(monotonic_ms());
    assert(physical.writes==drag_writes && drag.phase()==drag_svc::OBSERVE &&
           arbiter.rejected_button_events()==prior_rejections+1);
    write_line(fd,"TARGET "+id+" 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n");
    assert(exchange_result(true).status==ResultStatus::ACCEPTED && motion.sent==1);
    write_line(fd,"END "+id+" 2\n");
    assert(exchange_result(true).status==ResultStatus::COMPLETED);
    assert(arbiter.state()==State::Motion && !motion.marked && physical.writes==drag_writes);
    send_begin();
    assert(exchange_result(true).status==ResultStatus::REJECTED);
    set_button(1-arm,false);
    coordinator.tick(monotonic_ms()); drag.tick(monotonic_ms());
    assert(arbiter.state()==State::Idle && physical.writes==drag_writes);
    // The suppressed press is not replayed; a new edge starts a new drag.
    set_button(1-arm,true);
    for (int k=0; k<24 && drag.phase()!=drag_svc::ACTIVE; ++k) tick_drag();
    assert(drag.dragging(1-arm) && physical.writes==drag_writes+3);
    set_button(1-arm,false);
    for (int k=0; k<24 && drag.phase()!=drag_svc::OBSERVE; ++k) tick_drag();
    assert(arbiter.state()==State::Idle && !physical.marked);
    close(fd); server.stop();
    std::ostringstream csv;
    drag_trace.dump(csv);
    const auto phases = csv.str();
    for (const char* event : {"drag_tick,", "drag_activate,", "drag_exit,", "drag_entry_step,"})
        assert(phases.find(event) != std::string::npos);
}
void test_schedule_trace(const char* output_path) {
    ScheduleTrace small(2);
    for (const char* event : {"first", "second", "third"}) small.record(event, 1);
    std::ostringstream bounded;
    small.dump(bounded);
    assert(bounded.str().find("# overwritten=1") != std::string::npos);
    assert(bounded.str().find("first,") == std::string::npos);
    assert(bounded.str().find("second,") < bounded.str().find("third,"));

    ScheduleTrace trace(4096);
    ControlServer server(0);
    server.set_trace(&trace);
    server.start();
    Backend backend;
    backend.block = "reboot_fence_unverified";
    ControlArbiter arbiter;
    std::ostringstream log;
    ControlCoordinator coordinator(arbiter, backend, [&](const Result& reply, std::uint64_t generation) {
        std::string wire;
        return serialize_result(reply, wire) && server.send_result(wire, generation, reply.trace_id);
    }, 1000);
    coordinator.set_trace(&trace);
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    assert(fd >= 0);
    timeval timeout = {2, 0};
    assert(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(server.bound_port());
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    assert(connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    const std::string begin = "BEGIN " + read_line(fd).substr(6, 32) + "\n";
    write_line(fd, begin);
    RuntimeHooks hooks;
    hooks.trace = &trace;
    hooks.clock = monotonic_ms;
    const auto deadline = monotonic_ms() + 2000;
    bool blocked_owner = false, closed_by_server = false;
    hooks.stopping = [&] { assert(monotonic_ms() < deadline); return closed_by_server; };
    hooks.poll_passive = [](int timeout_ms, bool) {
        std::this_thread::sleep_for(std::chrono::milliseconds(timeout_ms));
        return 0;
    };
    hooks.recover_startup = hooks.tick_grippers = [](std::uint64_t) {};
    hooks.control_available = [] { return true; };
    hooks.consume_disconnect = [] {};
    hooks.observe_idle_motion = [](std::uint64_t) { return true; };
    hooks.dispatch = [&] { dispatch_control(server, coordinator, monotonic_ms, log); };
    hooks.tick_control = [&](std::uint64_t t) { coordinator.tick(t); };
    hooks.tick_drag = [&](std::uint64_t) {
        pollfd readable = {fd, POLLIN, 0};
        if (poll(&readable, 1, 0) <= 0) return;
        if (!blocked_owner) {
            Result reply;
            assert(parse_result(read_line(fd), reply) && reply.status == ResultStatus::REJECTED);
            blocked_owner = true;
            write_line(fd, begin);
            // A real wall-clock delay on the owner thread, not a fake SDK or network timer.
            std::this_thread::sleep_for(std::chrono::milliseconds(180));
        } else {
            char byte;
            assert(recv(fd, &byte, 1, 0) == 0); // dispatch expiry disconnects, no reply
            closed_by_server = true;
        }
    };
    hooks.shutdown_control = [&] { coordinator.shutdown(); };
    hooks.stop_control = [&] { server.stop(); };
    hooks.shutdown_drag = [](std::uint64_t) {};
    hooks.release_sdk = [] { return true; };
    ServiceRuntime runtime(hooks);
    assert(runtime.run(0) == 0 && backend.preparations == 0 && backend.sent == 0);
    close(fd);
    std::ostringstream csv;
    trace.dump(csv);
    const auto text = csv.str();
    std::istringstream lines(text);
    std::string line;
    unsigned correlated = 0, expired = 0;
    while (std::getline(lines, line)) {
        const auto event = line.substr(0, line.find(','));
        if ((event == "request_enqueued" || event == "request_dequeued" || event == "reply_rejected" ||
             event == "reply_queued" || event == "reply_socket_written") &&
            line.find(",1,1,0", line.size() - 6) != std::string::npos) ++correlated;
        if (event == "dispatch_expired" && line.find(",1,2,0", line.size() - 6) != std::string::npos) ++expired;
    }
    assert(correlated == 5 && expired == 1 && text.find("owner_cycle,") != std::string::npos);
    if (output_path) {
        std::ofstream out(output_path);
        out << text;
        out.close();
        assert(out);
    }
}
}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::strcmp(argv[1], "--activation-yields") == 0) {
        test_activation_precheck_yields_to_owner();
        return 0;
    }
    for (int arm = 0; arm < 2; ++arm)
        for (bool persistent : {false, true}) test_passive_read_failure_during_entry(arm, persistent);
    test_activation_precheck_yields_to_owner();
    test_schedule_trace(argc == 2 ? argv[1] : nullptr);
    test_recovery_requires_new_session();
    test_pre_target_stop(true);
    test_pre_target_stop(false);
    test_shared_ownership(0,false);
    test_shared_ownership(1,false);
    test_shared_ownership(0,true);
    {
        reboot_recovery::Gate gate(true,false,MarkerState::PreviousBoot,MarkerState::Missing,
                                  [](const char*) {assert(false);return false;});
        Backend blocked; blocked.block=gate.reason();
        ControlServer server(0); server.start();
        ControlArbiter arbiter;
        ControlCoordinator coordinator(arbiter,blocked,[&](const Result& r,std::uint64_t gen) {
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
    ControlArbiter arbiter;
    ControlCoordinator coordinator(arbiter,backend,[&](const Result& r,std::uint64_t g){std::string s;return serialize_result(r,s)&&server.send_result(s,g);},1000);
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
