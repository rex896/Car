/* 自动生成：train_tiny.py export，勿手改。
 * 3 层 3x3 stride-2 卷积 + 全局平均池化 + FC，BN 已折进卷积，激活 ReLU。
 */
#include <stddef.h>
#include "tinynet.h"

#define C0 16
#define H0 48
#define W0 48
#define C1 32
#define H1 24
#define W1 24
#define C2 64
#define H2 12
#define W2 12

extern const float L0_W[], L0_B[];
extern const float L1_W[], L1_B[];
extern const float L2_W[], L2_B[];
extern const float FC_W[], FC_B[];

static float buf_a[36864], buf_b[36864];

static void conv3x3s2(const float *in, int cin, int h, int w,
                      const float *wt, const float *bs, int cout,
                      int oh, int ow, float *out)
{
    for (int oc = 0; oc < cout; ++oc) {
        const float *kp = wt + (size_t)oc * cin * 9;
        float *op = out + (size_t)oc * oh * ow;
        for (int oy = 0; oy < oh; ++oy) {
            for (int ox = 0; ox < ow; ++ox) {
                float acc = bs[oc];
                for (int ic = 0; ic < cin; ++ic) {
                    const float *ip = in + (size_t)ic * h * w;
                    const float *k = kp + ic * 9;
                    for (int ky = 0; ky < 3; ++ky) {
                        int iy = oy * 2 + ky - 1;
                        if (iy < 0 || iy >= h) continue;
                        for (int kx = 0; kx < 3; ++kx) {
                            int ix = ox * 2 + kx - 1;
                            if (ix < 0 || ix >= w) continue;
                            acc += k[ky * 3 + kx] * ip[iy * w + ix];
                        }
                    }
                }
                op[oy * ow + ox] = acc > 0.0f ? acc : 0.0f;
            }
        }
    }
}

int tinynet_forward(const float *in, float *logits)
{
    conv3x3s2(in,   3,  96, 96, L0_W, L0_B, C0, H0, W0, buf_a);
    conv3x3s2(buf_a, C0, H0, W0, L1_W, L1_B, C1, H1, W1, buf_b);
    conv3x3s2(buf_b, C1, H1, W1, L2_W, L2_B, C2, H2, W2, buf_a);

    float feat[C2];
    for (int c = 0; c < C2; ++c) {
        const float *p = buf_a + (size_t)c * H2 * W2;
        float s = 0.0f;
        for (int i = 0; i < H2 * W2; ++i) s += p[i];
        feat[c] = s / (float)(H2 * W2);
    }
    for (int k = 0; k < TINYNET_CLASSES; ++k) {
        float s = FC_B[k];
        for (int c = 0; c < C2; ++c) s += FC_W[k * C2 + c] * feat[c];
        logits[k] = s;
    }
    return 0;
}
