#include <math.h>
#include "delta.h"
#include "geometry.h"

#define RAD   0.017453293f
#define REACH (HORN_TO_STAGE - BALL_RAISE)      /* motor shaft to the ball on the stage, along the rod */

static const float LENGTH[3] = {ROD_LENGTH(TUBE_X), ROD_LENGTH(TUBE_Y), ROD_LENGTH(TUBE_Z)};

/* The stage with all horns in the middle, in the coordinates of the CAD.
 * Rod i: (zero[i] + r)^2 + the other two squared = length^2. So each zero follows from the sum of all three squares. */
static void middle(float zero[3])
{
    const float r = REACH - BALL_RAISE;
    float more[3], sum = 0, squares = 0;
    for (int i = 0; i < 3; i++) {
        more[i] = (LENGTH[i] - r) * (LENGTH[i] + r);
        sum += more[i];
        squares += more[i] * more[i];
    }
    const float b = 4 * r * r + 2 * sum, all = 2 * squares / (b + sqrtf(b * b - 12 * squares));
    for (int i = 0; i < 3; i++) {
        zero[i] = (more[i] - all) / (2 * r);
    }
}

/* From the ball on horn i to the ball on the stage: along the rod, along the horn's arm, along its shaft. */
static void rod(int i, const float zero[3], const float stage[3], float horn, float d[3])
{
    const float a = HORN_RIGHT * horn * RAD, s = sinf(a), c = cosf(a);
    d[0] = stage[i] + zero[i] + REACH - HORN_ARM * s - BALL_RAISE * c;
    d[1] = stage[(i + 1) % 3] + zero[(i + 1) % 3] + HORN_ARM - HORN_ARM * c + BALL_RAISE * s;
    d[2] = stage[(i + 2) % 3] + zero[(i + 2) % 3];
}

bool delta_horns(const float stage[3], float horn[3])
{
    float zero[3];
    middle(zero);
    const float arm = hypotf(HORN_ARM, BALL_RAISE), raise = atan2f(BALL_RAISE, HORN_ARM);
    for (int i = 0; i < 3; i++) {
        const float x = stage[i] + zero[i] + REACH, y = stage[(i + 1) % 3] + zero[(i + 1) % 3] + HORN_ARM,
                    z = stage[(i + 2) % 3] + zero[(i + 2) % 3];
        const float far = hypotf(x, y);
        const float cosine = (far * far + arm * arm + z * z - LENGTH[i] * LENGTH[i]) / (2 * arm * far);
        if (!(fabsf(cosine) <= 1)) {
            return false;
        }
        horn[i] = HORN_RIGHT * (atan2f(x, y) - acosf(cosine) - raise) / RAD;
    }
    return true;
}

static float determinant(const float a[3], const float b[3], const float c[3])
{
    return a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
}

/* Newton: move the stage until all three rods have the right length. */
bool delta_stage(const float horn[3], float stage[3])
{
    float zero[3];
    middle(zero);
    for (int round = 0; round < 12; round++) {
        float slope[3][3], wrong[3];                /* slope[axis][rod] */
        for (int i = 0; i < 3; i++) {
            float d[3];
            rod(i, zero, stage, horn[i], d);
            const float length = sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            for (int k = 0; k < 3; k++) {
                slope[(i + k) % 3][i] = d[k] / length;
            }
            wrong[i] = LENGTH[i] - length;
        }
        const float all = determinant(slope[0], slope[1], slope[2]);
        if (!(fabsf(all) > 0.05f)) {
            return false;
        }
        const float x = determinant(wrong, slope[1], slope[2]) / all, y = determinant(slope[0], wrong, slope[2]) / all,
                    z = determinant(slope[0], slope[1], wrong) / all;
        stage[0] += x;
        stage[1] += y;
        stage[2] += z;
        if (fabsf(x) + fabsf(y) + fabsf(z) < 5e-5f) {
            return true;
        }
    }
    return false;
}

float delta_tilt(const float stage[3], const float horn[3])
{
    float zero[3], straightest = 1;
    middle(zero);
    for (int i = 0; i < 3; i++) {
        float d[3];
        rod(i, zero, stage, horn[i], d);
        const float a = HORN_RIGHT * horn[i] * RAD, length = sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        const float at_horn = (d[0] * cosf(a) - d[1] * sinf(a)) / length, at_stage = d[0] / length;
        straightest = fminf(straightest, fminf(at_horn, at_stage));
    }
    return acosf(straightest) / RAD;
}
