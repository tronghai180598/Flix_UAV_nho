float roll_H = 0.0f;
float pitch_H = 0.0f;

static inline float approx_atan2_quadrant(float y, float z) {
 //   const float EPS = 1e-6f;

    float ay = fabsf(y);
    float az = fabsf(z);

    // float az_nz = (az < EPS ? EPS : az);
    // float ay_nz = (ay < EPS ? EPS : ay);

    float beta;
    if (ay <= az) {
        beta = M_PI * 0.25f * (ay / az);
    } else {
        beta = M_PI * 0.25f * (2.0f - az / ay);
    }

    float th;
    if (z > 0.0f) {
        th = (y >= 0.0f) ? +beta : -beta;
    } else if (z < 0.0f) {
        th = (y >= 0.0f)
           ? (M_PI - beta)
           : (-(M_PI) + beta);
    } else {
        if (y > 0.0f)      th =  0.5f * M_PI;
        else if (y < 0.0f) th = -0.5f * M_PI;
        else               th =  0.0f;
    }

    return th;
}

static inline float safe_sqrtf(float v) {
    return sqrtf(v < 0.f ? 0.f : v);
}

void update_attitude_from_acc(float ax, float ay, float az) {
    roll_H = approx_atan2_quadrant(ay, az);
    pitch_H = approx_atan2_quadrant(
        -ax, safe_sqrtf(ay*ay + az*az)
    );

    const float ANG_LIMIT = M_PI / 4.0f;
    if (roll_H >  ANG_LIMIT) roll_H =  ANG_LIMIT;
    if (roll_H < -ANG_LIMIT) roll_H = -ANG_LIMIT;
    if (pitch_H >  ANG_LIMIT) pitch_H =  ANG_LIMIT;
    if (pitch_H < -ANG_LIMIT) pitch_H = -ANG_LIMIT;
}