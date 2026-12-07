#include "ev_sender.h"

#include <string.h>

void ev_covariance(const float cov[3][3], float out[21]) {
    memset(out, 0, 21 * sizeof(float));
    /* row-major upper triangle: (0,0)=0 (0,1)=1 (0,5)=5 (1,1)=6 (1,5)=10
     * (2,2)=11 (3,3)=15 (4,4)=18 (5,5)=20 */
    out[0] = cov[0][0]; out[1] = cov[0][1]; out[5] = cov[0][2];
    out[6] = cov[1][1]; out[10] = cov[1][2];
    out[11] = 1e3f; out[15] = 1e3f; out[18] = 1e3f;
    out[20] = cov[2][2];
}

void ev_pack(mavlink_message_t *msg, uint8_t sysid, uint8_t compid, uint64_t usec,
             loc_pose_t pose, const float cov[3][3], float z, float roll, float pitch) {
    float c[21];
    ev_covariance(cov, c);
    mavlink_msg_vision_position_estimate_pack(sysid, compid, msg, usec, pose.x, pose.y, z,
                                              roll, pitch, loc_wrap(pose.yaw), c, 0);
}
