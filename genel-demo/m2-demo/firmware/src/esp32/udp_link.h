#pragma once
#include "comms/comms.h"
#include "fsm/controller.h"

// Starts the network task on core 0: Wi-Fi, mDNS (hexplorer.local), UDP 4210 in, telemetry on UDP 4211 at ~50 Hz.
// It only hands commands over (HexComms) and reads the telemetry snapshot (HexController): it never touches the servos.
void startNetwork(HexComms& comms, HexController& ctrl);
