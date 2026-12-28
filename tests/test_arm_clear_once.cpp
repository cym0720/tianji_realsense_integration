#include "arm_clear_once.hpp"
#include <cassert>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

using namespace arm_clear_once;
struct Scenario {
    int samples = 0, post = 0;
    int left_error = 0, right_error = 6;
    long left_ack = 0, right_ack = 0;
    bool freeze = false, reverse = false, pressed = false, moving = false;
    bool remain = false, recur = false, wrong_mode = false, lose_feedback = false, late_idle = false;
    bool unsafe_between = false, stale_between = false, block_left = false, block_right = false;
    std::vector<std::string> writes;

    Result run(bool check_only = false) {
        Ops ops{[&](Feedback& f) {
            if (writes.size() == 2 && lose_feedback) return false;
            const int n = ++samples;
            const int serial = (999950 + (writes.size() == 1 && stale_between ? 11 : n)) % 1000000;
            f.left = {serial, 0, 0, 0, 0, 0};
            f.right = {freeze ? 42 : (reverse ? 999999 - n : serial), 0, 0, 0, 0, 0};
            if (writes.size() < 2) {
                if (writes.empty() && left_error) { f.left.state = 100; f.left.error = left_error; }
                if (right_error) { f.right.state = 100; f.right.error = right_error; }
                if (pressed || (unsafe_between && !writes.empty())) f.left.button = 1;
                if (moving) f.right.velocity = std::numeric_limits<float>::quiet_NaN();
            } else {
                ++post;
                if (remain || (recur && post > 30) || (late_idle && post < 200)) {
                    f.right.state = 100; f.right.error = 6;
                } else if (wrong_mode) f.left.state = 3;
            }
            return true;
        }, [&](const char* name, long& result) {
            const bool left = std::strcmp(name, "RESET0") == 0;
            assert(left || std::strcmp(name, "RESET1") == 0);
            if (left ? block_left : block_right) return false;
            writes.push_back(name);
            result = left ? left_ack : right_ack;
            return true;
        }, [](unsigned) {}};
        if (check_only) ops.write = nullptr;
        return run_both(ops);
    }
    void assert_both_once() const {
        assert((writes == std::vector<std::string>{"RESET0", "RESET1"}));
    }
};
int main() {
    { Scenario s; s.left_error=6; assert(s.run(true).status == Status::Ready && s.writes.empty()); }
    for (int fault_mask : {1, 2, 3}) {
        Scenario s;
        s.left_error=(fault_mask & 1) ? 6 : 0;
        s.right_error=(fault_mask & 2) ? 6 : 0;
        assert(s.run().status == Status::Cleared && s.post == 200);
        s.assert_both_once();
    }
    { Scenario s; s.right_error=0; assert(s.run().status == Status::NotAttempted && s.writes.empty()); }
    { Scenario s; s.freeze=true; assert(s.run().status == Status::NotAttempted && s.writes.empty()); }
    { Scenario s; s.reverse=true; assert(s.run().status == Status::NotAttempted && s.writes.empty()); }
    { Scenario s; s.pressed=true; assert(s.run().status == Status::NotAttempted && s.writes.empty()); }
    { Scenario s; s.moving=true; assert(s.run().status == Status::NotAttempted && s.writes.empty()); }
    { Scenario s; s.right_error=13; assert(s.run().status == Status::NotAttempted && s.writes.empty()); }
    { Scenario s; s.left_error=15; assert(s.run().status == Status::NotAttempted && s.writes.empty()); }
    { Scenario s; s.remain=true; assert(s.run().status == Status::FaultPresent); s.assert_both_once(); }
    { Scenario s; s.recur=true; assert(s.run().status == Status::FaultReturned); s.assert_both_once(); }
    { Scenario s; s.wrong_mode=true; assert(s.run().status == Status::UnexpectedState); s.assert_both_once(); }
    { Scenario s; s.left_ack=-2; s.right_ack=-1; auto r=s.run(); assert(r.status == Status::Cleared && r.left.attempted && r.left.sdk_result == -2 && r.right.attempted && r.right.sdk_result == -1); s.assert_both_once(); }
    { Scenario s; s.lose_feedback=true; assert(s.run().status == Status::FeedbackLost); s.assert_both_once(); }
    { Scenario s; s.late_idle=true; assert(s.run().status == Status::FeedbackLost); s.assert_both_once(); }
    { Scenario s; s.unsafe_between=true; auto r=s.run(); assert(r.status == Status::UnexpectedState && r.left.attempted && !r.right.attempted && s.writes.size() == 1); }
    { Scenario s; s.stale_between=true; auto r=s.run(); assert(r.status == Status::FeedbackLost && r.left.attempted && !r.right.attempted && s.writes.size() == 1); }
    { Scenario s; s.block_left=true; assert(s.run().status == Status::WriteBlocked && s.writes.empty()); }
    { Scenario s; s.block_right=true; auto r=s.run(); assert(r.status == Status::WriteBlocked && r.left.attempted && !r.right.attempted && s.writes.size() == 1); }
}
