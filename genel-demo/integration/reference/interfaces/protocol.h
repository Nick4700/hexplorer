// Hexplorer wire protocol. DRAFT: not yet agreed by M2 + M5 (manual 12.1 rule 1).
// Rules: interfaces/protocol.md. Little-endian, packed, no strings.
// New fields are appended, never reordered; any layout change bumps HEX_PROTOCOL_VERSION.
#pragma once
#include <stdint.h>

#define HEX_PROTOCOL_VERSION 0
#define HEX_MAGIC            0x4858u  /* "HX" */

#define HEX_PORT_COMMAND     4210     /* robot listens  */
#define HEX_PORT_TELEMETRY   4211     /* bridge listens */

#define HEX_NUM_LEGS   6
#define HEX_NUM_JOINTS 18
#define HEX_NUM_TOF    7

enum HexMsgType : uint8_t {
  HEX_MSG_COMMAND     = 1,
  HEX_MSG_TELEMETRY   = 2,
  HEX_MSG_CALIBRATION = 3,
};

enum HexMode : uint8_t { HEX_MODE_REMOTE = 0, HEX_MODE_AUTONOMOUS = 1 };

enum HexGait : uint8_t { HEX_GAIT_TRIPOD = 0, HEX_GAIT_WAVE = 1, HEX_GAIT_RIPPLE = 2 /* target */ };

enum HexAction : uint8_t {
  HEX_ACTION_NONE = 0,
  HEX_ACTION_STAND,
  HEX_ACTION_SIT,
  HEX_ACTION_CROUCH,
  HEX_ACTION_SELF_RIGHT,
  HEX_ACTION_STOP,
  HEX_ACTION_CLIMB,  /* proposed by M4, to be agreed with M2 and M5 */
};

enum HexRobotState : uint8_t {
  HEX_STATE_BOOT = 0,
  HEX_STATE_IDLE,
  HEX_STATE_ARMED,
  HEX_STATE_ACTIVE,
  HEX_STATE_FAULT,
  HEX_STATE_ESTOP,
};

/* Feature switch bits */
#define HEX_FEAT_LEVELING        (1u << 0)
#define HEX_FEAT_AUTO_SELF_RIGHT (1u << 1)
#define HEX_FEAT_TOF_REFLEX      (1u << 2)

#pragma pack(push, 1)

struct HexHeader {
  uint16_t magic;    /* HEX_MAGIC */
  uint8_t  version;  /* HEX_PROTOCOL_VERSION */
  uint8_t  type;     /* HexMsgType */
  uint32_t seq;      /* sender sequence number */
};

/* Bridge -> robot, ~20 Hz. Full desired state every time (rule 1). */
struct HexCommand {
  HexHeader hdr;
  uint8_t  mode;            /* HexMode */
  uint8_t  armed;           /* 0/1 */
  float    v_forward;       /* m/s, body +x */
  float    v_sideways;      /* m/s, body +y */
  float    yaw_rate;        /* rad/s */
  uint8_t  gait;            /* HexGait */
  float    step_height;     /* m */
  float    step_length;     /* m */
  float    speed;           /* 0..1 scale of the gait clock */
  float    body_height;     /* m, offset from zero-pose height */
  uint8_t  action;          /* HexAction */
  uint8_t  action_counter;  /* increments once per new one-shot action (rule 2) */
  float    action_arg;      /* e.g. step height for CLIMB */
  uint8_t  features;        /* HEX_FEAT_* bits */
};

/* Robot -> bridge, ~50 Hz. */
struct HexTelemetry {
  HexHeader hdr;
  uint32_t t_ms;                       /* robot uptime */
  uint8_t  state;                      /* HexRobotState */
  uint32_t faults;                     /* bitmask, defined by M2 */
  uint32_t last_cmd_seq;
  float    q_cmd[HEX_NUM_JOINTS];      /* rad, commanded (not measured); leg-major: L1 q1..q3, R1, ... */
  float    foot_pos[HEX_NUM_LEGS][3];  /* m, body frame */
  float    roll, pitch, yaw;           /* rad */
  uint8_t  upside_down;                /* 0/1 */
  uint16_t tof_mm[HEX_NUM_TOF];        /* slot order (manual 5.3); 0xFFFF = invalid */
  float    bus_voltage;                /* V */
  float    current;                    /* A */
  float    power;                      /* W */
  float    energy;                     /* Wh */
  uint8_t  battery_state;              /* 0 ok, 1 warning, 2 cut-off */
  float    gait_phase;                 /* 0..1 */
  uint8_t  swing_mask;                 /* bit i = leg i swinging */
  uint16_t loop_time_us;               /* last control-loop duration */
};

/* Laptop -> robot, accepted only while idle. */
struct HexCalibration {
  HexHeader hdr;
  uint8_t  servo;      /* 0..17 */
  float    raw_angle;  /* rad, before calibration offset */
};

#pragma pack(pop)
