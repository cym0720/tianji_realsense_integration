#pragma once
#include <string>

// Explicit, time-limited read-only diagnostic. It owns one SDK session; it is
// not safe to assume coexistence with Platform or another SDK client.
int run_telemetry_readonly(const std::string& listen_ip, unsigned short port,
                           unsigned duration_s);
void stop_telemetry_readonly();
