/* Leg kinematics (FK, IK, joint limits) for one Hexplorer leg.
 *
 * Leg frame: origin on the coxa axis, x outward, y left, z up. Units: metres, radians.
 * Zero pose: coxa straight out, femur horizontal, tibia straight down.
 * Signs: coxa + = CCW from above, femur + = knee up, tibia + = foot outward.
 * All dimensions come from geometry.yaml through the generated hx_geometry.h.
 */
#ifndef HEXPLORER_KINEMATICS_H
#define HEXPLORER_KINEMATICS_H

#include "hx_geometry.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double x, y, z;
} hx_vec3;

typedef struct {
    double q1; /* coxa  */
    double q2; /* femur */
    double q3; /* tibia */
} hx_joints;

typedef enum {
    HX_OK = 0,
    HX_ERR_BAD_LEG,     /* leg index outside 0..5 */
    HX_ERR_UNREACHABLE, /* foot point too close, too far or too near the hip axis */
} hx_status;

typedef enum {
    HX_LIMITS_OK = 0,
    HX_LIMIT_COXA,
    HX_LIMIT_FEMUR,
    HX_LIMIT_TIBIA, /* outside the envelope or the coupled femur/tibia table */
} hx_limit_result;

/* Foot position in the leg frame from joint angles. Returns HX_ERR_BAD_LEG for a bad leg. */
hx_status hx_leg_fk(int leg, hx_joints q, hx_vec3 *foot);

/* Joint angles for a foot position in the leg frame (knee-up solution).
 * Only geometry is checked here; use hx_check_limits for joint limits. */
hx_status hx_leg_ik(int leg, hx_vec3 foot, hx_joints *q);

/* Check joint angles against geometry.yaml limits.
 * Coxa: hard limit. Femur and tibia: envelope and coupled table, shrunk by margin_rad
 * on both sides (CLAUDE.md asks for 5 degrees: HX_DEFAULT_MARGIN). */
hx_limit_result hx_check_limits(hx_joints q, double margin_rad);

/* Frame conversion. Body frame: origin at the body centre, x forward, y left, z up.
 * Leg frame: see above. Both return HX_ERR_BAD_LEG for a bad leg index. */
hx_status hx_body_to_leg(int leg, hx_vec3 p_body, hx_vec3 *p_leg);
hx_status hx_leg_to_body(int leg, hx_vec3 p_leg, hx_vec3 *p_body);

#define HX_DEFAULT_MARGIN (5.0 * 3.14159265358979323846 / 180.0)

#ifdef __cplusplus
}
#endif

#endif /* HEXPLORER_KINEMATICS_H */
