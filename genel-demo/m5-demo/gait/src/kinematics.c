#include "hexplorer/kinematics.h"

#include <math.h>

static int leg_ok(int leg) { return leg >= 0 && leg < HX_NUM_LEGS; }

hx_status hx_leg_fk(int leg, hx_joints q, hx_vec3 *foot)
{
    if (!leg_ok(leg)) return HX_ERR_BAD_LEG;
    const double l = HX_LEG_FOOT_LATERAL_OFFSET[leg];

    /* In the plane of the leg (after coxa rotation): x along the leg, z up. */
    const double a = q.q2;        /* femur direction angle above horizontal */
    const double b = q.q2 + q.q3; /* tibia direction is (sin b, -cos b)     */
    const double px = HX_FEMUR_AXIS_OFFSET_X + HX_FEMUR_LENGTH * cos(a) + HX_TIBIA_LENGTH * sin(b);
    const double pz = HX_FEMUR_AXIS_OFFSET_Z + HX_FEMUR_LENGTH * sin(a) - HX_TIBIA_LENGTH * cos(b);

    /* The plane sits at sideways offset l; the coxa turns everything about z. */
    const double c = cos(q.q1), s = sin(q.q1);
    foot->x = c * px - s * l;
    foot->y = s * px + c * l;
    foot->z = pz;
    return HX_OK;
}

hx_status hx_leg_ik(int leg, hx_vec3 foot, hx_joints *q)
{
    if (!leg_ok(leg)) return HX_ERR_BAD_LEG;
    const double l = HX_LEG_FOOT_LATERAL_OFFSET[leg];
    const double Lf = HX_FEMUR_LENGTH, Lt = HX_TIBIA_LENGTH;

    const double u2 = foot.x * foot.x + foot.y * foot.y - l * l;
    if (u2 < 0.0) return HX_ERR_UNREACHABLE; /* foot closer to the hip axis than its plane */
    const double u = sqrt(u2);

    const double r = u - HX_FEMUR_AXIS_OFFSET_X;
    const double h = foot.z - HX_FEMUR_AXIS_OFFSET_Z;

    const double s3 = (r * r + h * h - Lf * Lf - Lt * Lt) / (2.0 * Lf * Lt);
    if (s3 < -1.0 || s3 > 1.0) return HX_ERR_UNREACHABLE;
    const double q3 = asin(s3);

    q->q1 = atan2(foot.y, foot.x) - atan2(l, u);
    q->q2 = atan2(h, r) - atan2(-Lt * cos(q3), Lf + Lt * s3);
    q->q3 = q3;
    return HX_OK;
}

/* Tibia interval allowed at femur angle q2: between table rows, use the intersection
 * of the two neighbouring rows. Returns 0 if q2 is outside the table. */
static int tibia_interval(double q2, double *lo, double *hi)
{
    const double eps = 1e-9;
    const int n = HX_COUPLED_ROWS;
    if (q2 < HX_COUPLED_FEMUR[0] - eps || q2 > HX_COUPLED_FEMUR[n - 1] + eps) return 0;
    for (int i = 0; i < n; i++) {
        if (fabs(q2 - HX_COUPLED_FEMUR[i]) <= eps) { /* exactly on a row */
            *lo = HX_COUPLED_TIBIA_MIN[i];
            *hi = HX_COUPLED_TIBIA_MAX[i];
            return 1;
        }
    }
    for (int i = 0; i + 1 < n; i++) {
        if (q2 > HX_COUPLED_FEMUR[i] && q2 < HX_COUPLED_FEMUR[i + 1]) {
            *lo = fmax(HX_COUPLED_TIBIA_MIN[i], HX_COUPLED_TIBIA_MIN[i + 1]);
            *hi = fmin(HX_COUPLED_TIBIA_MAX[i], HX_COUPLED_TIBIA_MAX[i + 1]);
            return 1;
        }
    }
    return 0;
}

hx_limit_result hx_check_limits(hx_joints q, double m)
{
    if (q.q1 < HX_COXA_MIN || q.q1 > HX_COXA_MAX) return HX_LIMIT_COXA;
    if (q.q2 < HX_FEMUR_MIN + m || q.q2 > HX_FEMUR_MAX - m) return HX_LIMIT_FEMUR;
    if (q.q3 < HX_TIBIA_MIN + m || q.q3 > HX_TIBIA_MAX - m) return HX_LIMIT_TIBIA;
    double lo, hi;
    if (!tibia_interval(q.q2, &lo, &hi)) return HX_LIMIT_FEMUR;
    if (q.q3 < lo + m || q.q3 > hi - m) return HX_LIMIT_TIBIA;
    return HX_LIMITS_OK;
}

hx_status hx_leg_to_body(int leg, hx_vec3 p, hx_vec3 *out)
{
    if (leg < 0 || leg >= HX_NUM_LEGS) return HX_ERR_BAD_LEG;
    double c = cos(HX_LEG_YAW[leg]), s = sin(HX_LEG_YAW[leg]);
    out->x = HX_LEG_HIP_X[leg] + c * p.x - s * p.y;
    out->y = HX_LEG_HIP_Y[leg] + s * p.x + c * p.y;
    out->z = p.z;
    return HX_OK;
}

hx_status hx_body_to_leg(int leg, hx_vec3 p, hx_vec3 *out)
{
    if (leg < 0 || leg >= HX_NUM_LEGS) return HX_ERR_BAD_LEG;
    double dx = p.x - HX_LEG_HIP_X[leg], dy = p.y - HX_LEG_HIP_Y[leg];
    double c = cos(HX_LEG_YAW[leg]), s = sin(HX_LEG_YAW[leg]);
    out->x = c * dx + s * dy;
    out->y = -s * dx + c * dy;
    out->z = p.z;
    return HX_OK;
}
