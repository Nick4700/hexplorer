// Host simulator of the robot side: the same firmware core (comms, state machine, safety, servo output, controller)
// behind real UDP sockets, with a mock hardware layer. Replaces the virtual robot in M5's app:
//     m2_sim --port 4210 --tele-port 4211        and        python hexplorer_app.py --robot none
// Faults can be injected: --no-pca --no-imu --no-ina --vbat-script "0:8.2,10:7.1,20:6.5" (seconds:volts).
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "comms/comms.h"
#include "fsm/controller.h"
#include "host/mock_hal.h"
#include "motion/motion.h"

int main(int argc, char** argv) {
  int port = HEX_PORT_COMMAND, tele_port = HEX_PORT_TELEMETRY;
  uint32_t faults = 0;
  std::vector<std::pair<double, float>> script;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--port" && i + 1 < argc) port = atoi(argv[++i]);
    else if (a == "--tele-port" && i + 1 < argc) tele_port = atoi(argv[++i]);
    else if (a == "--no-pca") faults |= HEX_FAULT_SERVO_DRIVER;
    else if (a == "--no-imu") faults |= HEX_FAULT_IMU_MISSING;
    else if (a == "--no-ina") faults |= HEX_FAULT_POWER_MISSING;
    else if (a == "--vbat-script" && i + 1 < argc) {
      char* s = strdup(argv[++i]);
      for (char* tok = strtok(s, ","); tok; tok = strtok(nullptr, ","))
        script.push_back({atof(tok), (float)atof(strchr(tok, ':') + 1)});
    } else { fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
  }

  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(port);
  if (bind(fd, (sockaddr*)&addr, sizeof addr) != 0) { perror("bind"); return 1; }

  MockHal hal;
  hal.useRealClock();
  hal.boot_faults = faults;
  HexComms comms;
  StubMotion motion;
  HexController ctrl(hal, comms, motion);
  ctrl.boot();
  fprintf(stderr, "m2_sim: UDP %d in, telemetry to %d, state %u faults 0x%x\n", port, tele_port, ctrl.state(), ctrl.faults());

  sockaddr_in bridge{};
  bool have_bridge = false;
  uint32_t seq = 0, last_state = ctrl.state(), next_tick = hal.nowUs();
  const uint32_t t_start = hal.nowUs();
  for (;;) {
    int wait_ms = (int)((int32_t)(next_tick - hal.nowUs()) / 1000);
    pollfd p{fd, POLLIN, 0};
    if (wait_ms > 0) poll(&p, 1, wait_ms);
    for (;;) {                                           // drain the socket
      uint8_t buf[256];
      sockaddr_in from{};
      socklen_t fl = sizeof from;
      ssize_t n = recvfrom(fd, buf, sizeof buf, MSG_DONTWAIT, (sockaddr*)&from, &fl);
      if (n < 0) break;
      if (comms.onPacket(buf, (size_t)n, hal.nowUs() / 1000) == HexRx::OK) { bridge = from; bridge.sin_port = htons(tele_port); have_bridge = true; }
    }
    if ((int32_t)(hal.nowUs() - next_tick) < 0) continue;
    next_tick += kTickMs * 1000;
    const double t = (hal.nowUs() - t_start) * 1e-6;
    for (auto& s : script) if (t >= s.first) hal.volts = s.second;
    ctrl.tick();
    if (ctrl.state() != last_state) { fprintf(stderr, "m2_sim: state %u -> %u, faults 0x%x\n", last_state, ctrl.state(), ctrl.faults()); last_state = ctrl.state(); }
    HexTelemetry tm;
    if (have_bridge && ctrl.telemetry(tm)) {
      tm.hdr.seq = seq++;
      sendto(fd, &tm, sizeof tm, 0, (sockaddr*)&bridge, sizeof bridge);
    }
  }
}
