#pragma once 

#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

typedef union {
    float v[3];
    struct {
       float x,y,z;
    };
} fpVector3_t;

// 状态枚举
typedef enum {
    ZERO_CALIBRATION_NONE = 0,
    ZERO_CALIBRATION_IN_PROGRESS,
    ZERO_CALIBRATION_DONE,
    ZERO_CALIBRATION_FAIL,
} zeroCalibrationState_e;

typedef struct stdev_s {
    // m_oldM, m_newM: 旧的和新的均值
    // m_oldS, m_newS: 旧的和新的平方和
    // m_n: 已处理的数据点数量
    float m_oldM, m_newM, m_oldS, m_newS;
    int m_n;
} stdev_t;

// 过程状态参数结构
typedef struct {
    zeroCalibrationState_e  state;
    uint32_t                startTimeMs;
    uint32_t                windowSizeMs;
    bool                    allowFailure;
    unsigned                sampleCount;
    float                   stdDevThreshold;
} zeroCalibrationParams_t;

typedef struct {
    float                   accumulatedValue;
    stdev_t                 stdDev;
} zeroCalibrationValue_t;

// 标量校准数据结构
typedef struct {
    zeroCalibrationParams_t params;
    zeroCalibrationValue_t  val;
} zeroCalibrationScalar_t;

// 矢量校准数据结构
typedef struct {
    zeroCalibrationParams_t params;
    zeroCalibrationValue_t  val[3]; // 各轴方差数组
} zeroCalibrationVector_t;

void zeroCalibrationStartS(zeroCalibrationScalar_t * s, uint32_t window, float threshold, bool allowFailure);
bool zeroCalibrationIsCompleteS(zeroCalibrationScalar_t * s);
bool zeroCalibrationIsSuccessfulS(zeroCalibrationScalar_t * s);
void zeroCalibrationAddValueS(zeroCalibrationScalar_t * s, const float v);
void zeroCalibrationGetZeroS(zeroCalibrationScalar_t * s, float * v);

void zeroCalibrationStartV(zeroCalibrationVector_t * s, uint32_t window, float threshold, bool allowFailure);
bool zeroCalibrationIsCompleteV(zeroCalibrationVector_t * s);
bool zeroCalibrationIsSuccessfulV(zeroCalibrationVector_t * s);
void zeroCalibrationAddValueV(zeroCalibrationVector_t * s, const fpVector3_t * v);
void zeroCalibrationGetZeroV(zeroCalibrationVector_t * s, fpVector3_t * v);
void devClear(stdev_t *dev);
void devPush(stdev_t *dev, float x);
float devVariance(stdev_t *dev);
float devStandardDeviation(stdev_t *dev);
