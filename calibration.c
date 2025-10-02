#include <stdint.h>
#include <string.h>
#include <math.h>

#include "calibration.h"

// 此程序不包含校准拟合相关计算
// 仅仅是将多个近似点数据平均为单个点数据
// 例如在ACC校准时 从多个采样点中计算平均采样点 并计算标准差是否符合要求

//////////////////////////////////////////方差计算相关//////////////////////////////////////////

void devClear(stdev_t *dev)
{
    dev->m_n = 0; // 清零样本点数量
}

void devPush(stdev_t *dev, float x)
{
    dev->m_n++;
    if (dev->m_n == 1) {
        dev->m_oldM = dev->m_newM = x;
        dev->m_oldS = 0.0f;
    } else {
        dev->m_newM = dev->m_oldM + (x - dev->m_oldM) / dev->m_n;
        dev->m_newS = dev->m_oldS + (x - dev->m_oldM) * (x - dev->m_newM);
        dev->m_oldM = dev->m_newM;
        dev->m_oldS = dev->m_newS;
    }
}

// 计算当前数据集的方差
// 当数据点数量大于 1 时，返回 m_newS / (m_n - 1)（使用样本方差公式，除以 n-1）
// 当数据点数量小于等于 1 时，返回 0（无法计算有意义的方差）
float devVariance(stdev_t *dev)
{
    return ((dev->m_n > 1) ? dev->m_newS / (dev->m_n - 1) : 0.0f);
}

// 计算当前数据集的标准差
// 返回方差的平方根（标准差 = √方差）
float devStandardDeviation(stdev_t *dev)
{
    return sqrtf(devVariance(dev));
}

void zeroCalibrationStartS(zeroCalibrationScalar_t * s, uint32_t window, float threshold, bool allowFailure)
{
    // Reset parameters and state
    s->params.state = ZERO_CALIBRATION_IN_PROGRESS;
    s->params.startTimeMs = 0;
    s->params.windowSizeMs = window;
    s->params.stdDevThreshold = threshold;
    s->params.allowFailure = allowFailure;

    s->params.sampleCount = 0;
    s->val.accumulatedValue = 0;
    devClear(&s->val.stdDev);
}

//////////////////////////////////////////方差计算相关//////////////////////////////////////////

//////////////////////////////////////////标量校准相关//////////////////////////////////////////

bool zeroCalibrationIsCompleteS(zeroCalibrationScalar_t * s)
{
    return !(s->params.state == ZERO_CALIBRATION_IN_PROGRESS);
}

bool zeroCalibrationIsSuccessfulS(zeroCalibrationScalar_t * s)
{
    return (s->params.state == ZERO_CALIBRATION_DONE);
}

void zeroCalibrationAddValueS(zeroCalibrationScalar_t * s, const float v)
{
    if (s->params.state != ZERO_CALIBRATION_IN_PROGRESS) {
        return;
    }

    // An unknown delay may have passed between `zeroCalibrationStartS` and first sample acquisition
    // therefore our window measurement might be incorrect
    // To account for that we reset the startTimeMs when acquiring the first sample
    if (s->params.sampleCount == 0 && s->params.startTimeMs == 0) {
        s->params.startTimeMs = millis();
    }

    // Add value
    s->val.accumulatedValue += v;
    s->params.sampleCount++;
    devPush(&s->val.stdDev, v);

    // Check if calibration is complete
    if ((millis() - s->params.startTimeMs) > s->params.windowSizeMs) {
        const float stddev = devStandardDeviation(&s->val.stdDev);

        if (stddev > s->params.stdDevThreshold) {
            if (!s->params.allowFailure) {
                // If deviation is too big && no failure allowed - restart calibration
                // TODO :: some safeguard should exist which will not allow to keep on calibrating for ever
                s->params.startTimeMs = millis();
                s->params.sampleCount = 0;
                s->val.accumulatedValue = 0;
                devClear(&s->val.stdDev);
            }
            else {
                // We are allowed to fail
                s->params.state = ZERO_CALIBRATION_FAIL;
            }
        }
        else {
            // All seems ok - calculate average value
            s->val.accumulatedValue = s->val.accumulatedValue / s->params.sampleCount;
            s->params.state = ZERO_CALIBRATION_DONE;
        }
    }
}

void zeroCalibrationGetZeroS(zeroCalibrationScalar_t * s, float * v)
{
    if (s->params.state != ZERO_CALIBRATION_DONE) {
        *v = 0.0f;
    }
    else {
        *v = s->val.accumulatedValue;
    }
}

//////////////////////////////////////////标量校准相关//////////////////////////////////////////

//////////////////////////////////////////向量校准相关//////////////////////////////////////////

// window: 一般设置为采样持续时间(ms)
// threshold: 标准差阈值，当标准差大于该阈值时，认为标定失败 一般设置为acc.dev.acc_1G * 0.05f
// allowFailure: 
void zeroCalibrationStartV(zeroCalibrationVector_t * s, uint32_t window, float threshold, bool allowFailure)
{
    // Reset parameters and state
    s->params.state = ZERO_CALIBRATION_IN_PROGRESS; // 设置状态为校准过程中
    s->params.startTimeMs = millis(); // 记录校准开始时间
    s->params.windowSizeMs = window;
    s->params.stdDevThreshold = threshold;
    s->params.allowFailure = allowFailure;

    s->params.sampleCount = 0; // 复位样本计数
    for (int i = 0; i < 3; i++) { // 复位各轴方差计算数据结构
        s->val[i].accumulatedValue = 0; // 复位累积值
        devClear(&s->val[i].stdDev); // 复位方差计算相关结构
    }
}

bool zeroCalibrationIsCompleteV(zeroCalibrationVector_t * s)
{
    return !(s->params.state == ZERO_CALIBRATION_IN_PROGRESS);
}

bool zeroCalibrationIsSuccessfulV(zeroCalibrationVector_t * s)
{
    return (s->params.state == ZERO_CALIBRATION_DONE);
}

// 零偏校正添加向量数据
void zeroCalibrationAddValueV(zeroCalibrationVector_t * s, const fpVector3_t * v)
{
    if (s->params.state != ZERO_CALIBRATION_IN_PROGRESS) {
        return;
    }

    // Add value
    for (int i = 0; i < 3; i++) {
        s->val[i].accumulatedValue += v->v[i];
        devPush(&s->val[i].stdDev, v->v[i]);
    }

    s->params.sampleCount++;

    // Check if calibration is complete
    if ((millis() - s->params.startTimeMs) > s->params.windowSizeMs) {
        // 采样时间已经达到
        bool needRecalibration = false;
        
        for (int i = 0; i < 3 && !needRecalibration; i++) {
            const float stddev = devStandardDeviation(&s->val[i].stdDev);
            //debug[i] = stddev;
            if (stddev > s->params.stdDevThreshold) { // 判断方差是否大于阈值
                needRecalibration = true;
            }
        }

        if (needRecalibration) { // 方差大于阈值 需要重新校准
            if (!s->params.allowFailure) { // 若不允许采集失败 则重新开始校准
                // If deviation is too big - restart calibration
                s->params.startTimeMs = millis();
                s->params.sampleCount = 0;
                for (int i = 0; i < 3; i++) {
                    s->val[i].accumulatedValue = 0;
                    devClear(&s->val[i].stdDev);
                }
            }
            else { // We are allowed to fail
                s->params.state = ZERO_CALIBRATION_FAIL;
            }
        }
        else { // 方差小于阈值 校准成功
            // All seems ok - calculate average value
            s->val[0].accumulatedValue = s->val[0].accumulatedValue / s->params.sampleCount;
            s->val[1].accumulatedValue = s->val[1].accumulatedValue / s->params.sampleCount;
            s->val[2].accumulatedValue = s->val[2].accumulatedValue / s->params.sampleCount;
            s->params.state = ZERO_CALIBRATION_DONE;
        }
    }
}

void zeroCalibrationGetZeroV(zeroCalibrationVector_t * s, fpVector3_t * v)
{
    if (s->params.state != ZERO_CALIBRATION_DONE) {
        vectorZero(v);
    }
    else {
        v->v[0] = s->val[0].accumulatedValue;
        v->v[1] = s->val[1].accumulatedValue;
        v->v[2] = s->val[2].accumulatedValue;
    }    
}

//////////////////////////////////////////向量校准相关//////////////////////////////////////////
