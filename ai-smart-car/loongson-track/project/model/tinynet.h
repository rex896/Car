/* 自动生成：train_tiny.py export，勿手改。 */
#ifndef TINYNET_H
#define TINYNET_H

#define TINYNET_SIZE    96
#define TINYNET_CLASSES 2   /* 0 = empty, 1 = person */

/* chw:    3 * SIZE * SIZE 个 float，RGB 三平面，值域 [-1,1]（= rgb/127.5 - 1）
 * logits: CLASSES 个 float，未归一化；要概率自己 softmax
 * 注意：内部用静态缓冲，不可重入。 */
int tinynet_forward(const float *chw, float *logits);

#endif
