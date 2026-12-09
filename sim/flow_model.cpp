#include "flow_model.h"
#include <cmath>

void FlowModel::init(unsigned seed) {
    rng_.seed(seed);
    estX = estY = 0;
    measVx = measVy = 0;
    biasX = biasY = 0;
}

// 自己用 Box-Muller 把均匀随机数变成正态随机数，
// 这样换编译器也得到同样的数（标准库的 normal_distribution 各编译器实现不同）
float FlowModel::gauss() {
    const double u1 = (rng_() + 1.0) / 4294967297.0;   // (0,1)
    const double u2 = (rng_() + 1.0) / 4294967297.0;
    return (float)(std::sqrt(-2.0 * std::log(u1)) * std::cos(6.283185307179586 * u2));
}

void FlowModel::update(float trueVx, float trueVy, float dt) {
    // 偏差像醉汉走路一样随机游走
    const float step = biasWalk * std::sqrt(dt);
    biasX += step * gauss();
    biasY += step * gauss();

    measVx = (1.0f + scale) * trueVx + biasX + noiseStd * gauss();
    measVy = (1.0f + scale) * trueVy + biasY + noiseStd * gauss();

    estX += measVx * dt;
    estY += measVy * dt;
}

float FlowModel::speed() const {
    return std::sqrt(measVx * measVx + measVy * measVy);
}
