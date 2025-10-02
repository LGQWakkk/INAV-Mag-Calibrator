// 20251002 Wakkk Reading
// ACC Solve For Bias and Scale
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "mag_calib.h"
#include "acc_calib.h"

acc_t acc;                       // acc access functions

zeroCalibrationVector_t zeroCalibration;

float accADC[XYZ_AXIS_COUNT];

filter_t accFilter[XYZ_AXIS_COUNT];
filterApplyFnPtr accSoftLpfFilterApplyFn;
void *accSoftLpfFilter[XYZ_AXIS_COUNT];

static EXTENDED_FASTRAM pt1Filter_t accVibeFloorFilter[XYZ_AXIS_COUNT];
static EXTENDED_FASTRAM pt1Filter_t accVibeFilter[XYZ_AXIS_COUNT];

static EXTENDED_FASTRAM filterApplyFnPtr accNotchFilterApplyFn;
static EXTENDED_FASTRAM void *accNotchFilter[XYZ_AXIS_COUNT];

static EXTENDED_FASTRAM float fAccZero[XYZ_AXIS_COUNT];
static EXTENDED_FASTRAM float fAccGain[XYZ_AXIS_COUNT];

// accZero: ACC 三轴零偏校准数据 默认数值0
// accGain: ACC 三轴增益校准数据 默认数值4096
// acc_lpf_hz: 低通滤波器默认截止频率 
// acc_notch_hz
// acc_notch_cutoff
// acc_soft_lpf_type

// 更新ACC校准系数 将int16_t类型转换为float类型
static void updateAccCoefficients(void)
{
    for(uint8_t i = 0; i < XYZ_AXIS_COUNT; i++){
        fAccZero[i] = (float)accelerometerConfig()->accZero.raw[i];
        fAccGain[i] = (float)accelerometerConfig()->accGain.raw[i] / 4096.0f;
    }
}

// ACC 初始化
bool accInit(uint32_t targetLooptime)
{
    memset(&acc, 0, sizeof(acc));
    acc.dev.imuSensorToUse = 0;
    acc.dev.acc_1G = 256; // set default
    acc.accTargetLooptime = targetLooptime;
    acc.accClipCount = 0;
    accInitFilters(); // 初始化滤波器
    updateAccCoefficients(); // 初始化校准系数
    for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
        acc.extremes[axis].min = 100;
        acc.extremes[axis].max = -100;
    }
    return true;
}

static bool calibratedPosition[6]; // 表示各个轴的校准数据是否已经采集完毕
static float accSamples[6][3]; // 六个方向的校准三轴校准数据

uint8_t accGetCalibrationAxisFlags(void)
{
    if (STATE(ACCELEROMETER_CALIBRATED)) {
        return 0x3F;    // All 6 bits are set
    }

    static const uint8_t bitMap[6] = { 0, 1, 3, 5, 2, 4 };      // A mapping of bits to match position indexes in Configurator
    uint8_t flags = 0;
    for (int i = 0; i < 6; i++) {
        if (calibratedPosition[i]) {
            flags |= (1 << bitMap[i]);
        }
    }

    return flags;
}

static int getPrimaryAxisIndex(float accADCData[3])
{
    // Work on a copy so we don't mess with accADC data
    float sample[3];

    applySensorAlignment(sample, accADCData, acc.dev.accAlign);

    // Tolerate up to atan(1 / 1.5) = 33 deg tilt (in worst case 66 deg separation between points)
    if ((ABS(sample[Z]) / 1.5f) > ABS(sample[X]) && (ABS(sample[Z]) / 1.5f) > ABS(sample[Y])) {
        //Z-axis
        return (sample[Z] > 0) ? 0 : 1;
    }
    else if ((ABS(sample[X]) / 1.5f) > ABS(sample[Y]) && (ABS(sample[X]) / 1.5f) > ABS(sample[Z])) {
        //X-axis
        return (sample[X] > 0) ? 2 : 3;
    }
    else if ((ABS(sample[Y]) / 1.5f) > ABS(sample[X]) && (ABS(sample[Y]) / 1.5f) > ABS(sample[Z])) {
        //Y-axis
        return (sample[Y] > 0) ? 4 : 5;
    }
    else
        return -1;
}

// ACC 开始校准触发函数
void accStartCalibration(void)
{
    int positionIndex = getPrimaryAxisIndex(accADC);
    // Fail if we can't detect the side
    if(positionIndex < 0){
        return;
    }
    // Fail if we have accelerometer fully calibrated and are NOT starting with TOP-UP position
    if(STATE(ACCELEROMETER_CALIBRATED) && positionIndex != 0){
        return;
    }
    // Top+up and first calibration cycle, reset everything
    if(positionIndex == 0){
        for(int axis = 0; axis < 6; axis++){ // 复位校准数据
            calibratedPosition[axis] = false;
            accSamples[axis][X] = 0;
            accSamples[axis][Y] = 0;
            accSamples[axis][Z] = 0;
        }
        DISABLE_STATE(ACCELEROMETER_CALIBRATED);
    }
    // Tolerate 5% variance in accelerometer readings
    zeroCalibrationStartV(&zeroCalibration, CALIBRATING_ACC_TIME_MS, acc.dev.acc_1G * 0.05f, true);
}

static bool allOrientationsHaveCalibrationDataCollected(void)
{
    // Return true only if we have calibration data for all 6 positions
    return calibratedPosition[0] && calibratedPosition[1] && calibratedPosition[2] &&
           calibratedPosition[3] && calibratedPosition[4] && calibratedPosition[5];
}

// 判断校准流程是否完成
bool accIsCalibrationComplete(void)
{
    return zeroCalibrationIsCompleteV(&zeroCalibration);
}

// 执行单次校准流程
static void performAcclerationCalibration(void)
{
    // Shortcut - no need to do any math if acceleromter is marked as calibrated
    // 若传感器已经校准完成，则直接返回
    if (STATE(ACCELEROMETER_CALIBRATED)) {
        return;
    }
    // If zero calibration logic is finished - no need to do anything
    if(accIsCalibrationComplete()){
        return;
    }
    fpVector3_t v;
    int positionIndex = getPrimaryAxisIndex(accADC);

    // Check if sample is usable
    if(positionIndex < 0){
        return;
    }

    if(!calibratedPosition[positionIndex]){
        v.v[X] = accADC[X];
        v.v[Y] = accADC[Y];
        v.v[Z] = accADC[Z];
        zeroCalibrationAddValueV(&zeroCalibration, &v);
        if(zeroCalibrationIsCompleteV(&zeroCalibration)){
            if(zeroCalibrationIsSuccessfulV(&zeroCalibration)){
                zeroCalibrationGetZeroV(&zeroCalibration, &v);
                accSamples[positionIndex][X] = v.v[X];
                accSamples[positionIndex][Y] = v.v[Y];
                accSamples[positionIndex][Z] = v.v[Z];
                calibratedPosition[positionIndex] = true;
            }else{
                calibratedPosition[positionIndex] = false;
            }
            beeperConfirmationBeeps(2);
        }
    }

    if(allOrientationsHaveCalibrationDataCollected()){
        sensorCalibrationState_t calState;
        float accTmp[3];
        bool calFailed = false;

        /* Calculate offset */
        sensorCalibrationResetState(&calState);

        // 准备偏置系数计算
        for(int axis = 0; axis < 6; axis++){
            sensorCalibrationPushSampleForOffsetCalculation(&calState, accSamples[axis]);
        }

        // 求解偏置系数
        if(!sensorCalibrationSolveForOffset(&calState, accTmp)){
            // 求解失败处理
            accTmp[X] = 0.0f;
            accTmp[Y] = 0.0f;
            accTmp[Z] = 0.0f;
            calFailed = true;
        }

        accelerometerConfigMutable()->accZero.raw[X] = lrintf(accTmp[X]);
        accelerometerConfigMutable()->accZero.raw[Y] = lrintf(accTmp[Y]);
        accelerometerConfigMutable()->accZero.raw[Z] = lrintf(accTmp[Z]);

        /* Not we can offset our accumulated averages samples and calculate scale factors and calculate gains */
        sensorCalibrationResetState(&calState);

        // 准备比例系数计算
        for(int axis = 0; axis < 6; axis++){
            float accSample[3];
            accSample[X] = accSamples[axis][X] - accelerometerConfig()->accZero.raw[X];
            accSample[Y] = accSamples[axis][Y] - accelerometerConfig()->accZero.raw[Y];
            accSample[Z] = accSamples[axis][Z] - accelerometerConfig()->accZero.raw[Z];
            sensorCalibrationPushSampleForScaleCalculation(&calState, axis / 2, accSample, acc.dev.acc_1G);
        }

        // 求解比例系数
        if(!sensorCalibrationSolveForScale(&calState, accTmp)){
            // 比例系数计算失败处理
            accTmp[X] = 1.0f;
            accTmp[Y] = 1.0f;
            accTmp[Z] = 1.0f;
            calFailed = true;
        }

        for(int axis = 0; axis < 3; axis++){
            accelerometerConfigMutable()->accGain.raw[axis] = lrintf(accTmp[axis] * 4096);
        }

        if(calFailed){ // 校准失败
            // If failed - don't save and also invalidate the calibration data for all positions
            for(int axis = 0; axis < 6; axis++){
                calibratedPosition[axis] = false;
            }
        }else{
            // saveConfigAndNotify(); // 这里可以将校准系数保存
            updateAccCoefficients(); // 更新所有校准相关系数
        }
    }
}

static void applyAccelerationZero(void)
{
    float tmp[XYZ_AXIS_COUNT];

    // Apply zero
    arm_sub_f32(accADC, fAccZero, tmp, XYZ_AXIS_COUNT);
    // Apply gain
    arm_mult_f32(tmp, fAccGain, accADC, XYZ_AXIS_COUNT);
}

/*
 * Calculate measured acceleration in body frame in m/s^2
 */
void accGetMeasuredAcceleration(fpVector3_t *measuredAcc)
{
    arm_scale_f32(acc.accADCf, GRAVITY_CMSS, measuredAcc->v, XYZ_AXIS_COUNT);
}

// 获取采集到的最大加速度值 单位g
const acc_extremes_t* accGetMeasuredExtremes(void)
{
    return (const acc_extremes_t *)&acc.extremes;
}

// 获取采集到的最大加速度模值 单位g
float accGetMeasuredMaxG(void)
{
    return acc.maxG;
}

void accUpdate(void)
{
    if (!acc.dev.readFn(&acc.dev)) {
        return;
    }
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        accADC[axis] = acc.dev.ADCRaw[axis];
        DEBUG_SET(DEBUG_ACC, axis, accADC[axis]);
    }

    // 校准相关
    performAcclerationCalibration();
    applyAccelerationZero();  

    applySensorAlignment(accADC, accADC, acc.dev.accAlign);
    applyBoardAlignment(accADC);

    // Calculate acceleration readings in G's
    for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
        acc.accADCf[axis] = (float)accADC[axis] / acc.dev.acc_1G;
    }

    // Before filtering check for clipping and vibration levels
    if (fabsf(acc.accADCf[X]) > ACC_CLIPPING_THRESHOLD_G || fabsf(acc.accADCf[Y]) > ACC_CLIPPING_THRESHOLD_G || fabsf(acc.accADCf[Z]) > ACC_CLIPPING_THRESHOLD_G) {
        acc.isClipped = true;
        acc.accClipCount++;
    }else{
        acc.isClipped = false;
    }

    // Calculate vibration levels
    // 振动水平估计计算更新
    for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
        // filter accel at 5hz 首先使用5hz滤波器滤除高频振动
        const float accFloorFilt = pt1FilterApply(&accVibeFloorFilter[axis], acc.accADCf[axis]);
        // calc difference from this sample and 5hz filtered value, square and filter at 2hz
        const float accDiff = acc.accADCf[axis] - accFloorFilt; // 计算差值
        // 更新振动水平方
        acc.accVibeSq[axis] = pt1FilterApply(&accVibeFilter[axis], accDiff * accDiff);
        // 更新整体振动水平
        acc.accVibe = fast_fsqrtf(acc.accVibeSq[X] + acc.accVibeSq[Y] + acc.accVibeSq[Z]);
    }

    // 原始加速度数值更新
    for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
        acc.accADCf[axis] = accSoftLpfFilterApplyFn(accSoftLpfFilter[axis], acc.accADCf[axis]);
    }

    // 陷波滤波器更新
    if(accelerometerConfig()->acc_notch_hz){
        for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
            acc.accADCf[axis] = accNotchFilterApplyFn(accNotchFilter[axis], acc.accADCf[axis]);
        }
    }
}

// Record extremes: min/max for each axis and acceleration vector modulus
// 更新ACC极值
// 数据来源: acc.accADCf[axis]
void updateAccExtremes(void)
{
    for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
        if (acc.accADCf[axis] < acc.extremes[axis].min) acc.extremes[axis].min = acc.accADCf[axis];
        if (acc.accADCf[axis] > acc.extremes[axis].max) acc.extremes[axis].max = acc.accADCf[axis];
    }
    float gforce = calc_length_pythagorean_3D(acc.accADCf[X], acc.accADCf[Y], acc.accADCf[Z]);
    if (gforce > acc.maxG) acc.maxG = gforce; // 更新最大加速度模值
}

// 获取ACC 三轴噪声水平
// 数值应该是标准差
void accGetVibrationLevels(fpVector3_t *accVibeLevels)
{
    accVibeLevels->x = fast_fsqrtf(acc.accVibeSq[X]);
    accVibeLevels->y = fast_fsqrtf(acc.accVibeSq[Y]);
    accVibeLevels->z = fast_fsqrtf(acc.accVibeSq[Z]);
}

// 获取整体振动水平
float accGetVibrationLevel(void)
{
    return acc.accVibe;
}

uint32_t accGetClipCount(void)
{
    return acc.accClipCount;
}

bool accIsClipped(void)
{
    return acc.isClipped;
}

void accSetCalibrationValues(void)
{
    if(
        ((accelerometerConfig()->accZero.raw[X] == 0) && (accelerometerConfig()->accZero.raw[Y] == 0) && (accelerometerConfig()->accZero.raw[Z] == 0) &&
        (accelerometerConfig()->accGain.raw[X] == 4096) && (accelerometerConfig()->accGain.raw[Y] == 4096) &&(accelerometerConfig()->accGain.raw[Z] == 4096))) {
        DISABLE_STATE(ACCELEROMETER_CALIBRATED);
    }else{
        ENABLE_STATE(ACCELEROMETER_CALIBRATED);
    }
}

// 初始化ACC 滤波器
// 例如使用一阶低通滤波器 双二阶低通滤波器 陷波滤波器
void accInitFilters(void)
{   
    accSoftLpfFilterApplyFn = nullFilterApply;
    if (acc.accTargetLooptime && accelerometerConfig()->acc_lpf_hz) {
        switch (accelerometerConfig()->acc_soft_lpf_type) 
        {
        case FILTER_PT1: // 一阶低通滤波器
            accSoftLpfFilterApplyFn = (filterApplyFnPtr)pt1FilterApply;
            for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                accSoftLpfFilter[axis] = &accFilter[axis].pt1;
                pt1FilterInit(accSoftLpfFilter[axis], accelerometerConfig()->acc_lpf_hz, US2S(acc.accTargetLooptime));
            }
            break;
        case FILTER_BIQUAD: // 双二阶滤波器
            accSoftLpfFilterApplyFn = (filterApplyFnPtr)biquadFilterApply;
            for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                accSoftLpfFilter[axis] = &accFilter[axis].biquad;
                biquadFilterInitLPF(accSoftLpfFilter[axis], accelerometerConfig()->acc_lpf_hz, acc.accTargetLooptime);
            }
            break;
        }
    }

    const float accDt = US2S(acc.accTargetLooptime);
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt1FilterInit(&accVibeFloorFilter[axis], ACC_VIBE_FLOOR_FILT_HZ, accDt);
        pt1FilterInit(&accVibeFilter[axis], ACC_VIBE_FILT_HZ, accDt);
    }

    biquadFilter_t accFilterNotch[XYZ_AXIS_COUNT]; // 陷波滤波器
    accNotchFilterApplyFn = nullFilterApply;
    if (acc.accTargetLooptime && accelerometerConfig()->acc_notch_hz) {
        accNotchFilterApplyFn = (filterApplyFnPtr)biquadFilterApply;
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            accNotchFilter[axis] = &accFilterNotch[axis];
            biquadFilterInitNotch(accNotchFilter[axis], acc.accTargetLooptime, accelerometerConfig()->acc_notch_hz, accelerometerConfig()->acc_notch_cutoff);
        }
    }
}
