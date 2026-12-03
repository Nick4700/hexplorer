// Hexplorer main controller firmware (ESP32 DevKit) [M2].
// Core 1: control task, 50 Hz: latest command -> state machine -> motion -> servo write -> sensor reads.
// Core 0: Wi-Fi and UDP, only handing over the latest command and sending telemetry (manual 6.1 rule 1).
#include <Arduino.h>

#include "comms/comms.h"
#include "esp32/hal_esp32.h"
#include "esp32/udp_link.h"
#include "fsm/controller.h"
#include "motion/motion.h"

static HexComms comms;
static StubMotion motion;      // replaced by M4's gait/ library when it is linked in (one step entry point)
static HexController* ctrl;

void setup() {
  Serial.begin(115200);
  ctrl = new HexController(esp32Hal(), comms, motion);
  ctrl->boot();                // servos stay off until a valid armed command arrives
  startNetwork(comms, *ctrl);
  Serial.printf("# hexplorer firmware: state %u, faults 0x%08x\n", ctrl->state(), (unsigned)ctrl->faults());
}

void loop() {
  static TickType_t last = xTaskGetTickCount();
  static uint32_t n = 0;
  ctrl->tick();
  if (++n % 100 == 0) {
    HexTelemetry t;
    if (ctrl->telemetry(t))
      Serial.printf("state %u faults 0x%x vbat %.2f V loop %u us rx %u drop %u\n", t.state, (unsigned)t.faults,
                    t.bus_voltage, t.loop_time_us, (unsigned)comms.accepted(), (unsigned)comms.dropped());
  }
  vTaskDelayUntil(&last, pdMS_TO_TICKS(kTickMs));
}
