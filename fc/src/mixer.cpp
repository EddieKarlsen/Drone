#include "mixer.hpp"

#include <math.h>

namespace mixer {

bool invert4x4(const float in[4][4], float out[4][4])
{
    float a[4][8];
    for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 4; c++) {
            a[r][c] = in[r][c];
            a[r][c + 4] = r == c ? 1.0f : 0.0f;
        }
    }

    for (int col = 0; col < 4; col++) {
        int pivot = col;
        for (int r = col + 1; r < 4; r++) {
            if (fabsf(a[r][col]) > fabsf(a[pivot][col])) {
                pivot = r;
            }
        }
        if (fabsf(a[pivot][col]) < 1e-9f) {
            return false;
        }
        if (pivot != col) {
            for (int c = 0; c < 8; c++) {
                const float tmp = a[col][c];
                a[col][c] = a[pivot][c];
                a[pivot][c] = tmp;
            }
        }
        const float inv_p = 1.0f / a[col][col];
        for (int c = 0; c < 8; c++) {
            a[col][c] *= inv_p;
        }
        for (int r = 0; r < 4; r++) {
            if (r != col) {
                const float factor = a[r][col];
                for (int c = 0; c < 8; c++) {
                    a[r][c] -= factor * a[col][c];
                }
            }
        }
    }

    for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 4; c++) {
            out[r][c] = a[r][c + 4];
        }
    }
    return true;
}

}  // namespace mixer
