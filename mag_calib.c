#include "mag_calib.h"

/**
 * Sensor offset calculation code based on Freescale's AN4246
 * Initial implementation by @HaukeRa
 * Modified to be re-usable by @DigitalEntity
 */

// 传感器校准复位
void sensorCalibrationResetState(sensorCalibrationState_t * state)
{
    for(int i = 0; i < 4; i++){
        for(int j = 0; j < 4; j++){
            state->XtX[i][j] = 0;
        }
        state->XtY[i] = 0;
    }
}

// 偏置求解样本添加
void sensorCalibrationPushSampleForOffsetCalculation(sensorCalibrationState_t * state, float sample[3])
{
    state->XtX[0][0] += sample[0] * sample[0];
    state->XtX[0][1] += sample[0] * sample[1];
    state->XtX[0][2] += sample[0] * sample[2];
    state->XtX[0][3] += sample[0];

    state->XtX[1][0] += sample[1] * sample[0];
    state->XtX[1][1] += sample[1] * sample[1];
    state->XtX[1][2] += sample[1] * sample[2];
    state->XtX[1][3] += sample[1];

    state->XtX[2][0] += sample[2] * sample[0];
    state->XtX[2][1] += sample[2] * sample[1];
    state->XtX[2][2] += sample[2] * sample[2];
    state->XtX[2][3] += sample[2];

    state->XtX[3][0] += sample[0];
    state->XtX[3][1] += sample[1];
    state->XtX[3][2] += sample[2];
    state->XtX[3][3] += 1;

    float squareSum = (sample[0] * sample[0]) + (sample[1] * sample[1]) + (sample[2] * sample[2]);
    state->XtY[0] += sample[0] * squareSum;
    state->XtY[1] += sample[1] * squareSum;
    state->XtY[2] += sample[2] * squareSum;
    state->XtY[3] += squareSum;
}

// 缩放系数求解样本添加
void sensorCalibrationPushSampleForScaleCalculation(sensorCalibrationState_t * state, int axis, float sample[3], int target)
{
    for(int i = 0; i < 3; i++){
        float scaledSample = (float)sample[i] / (float)target;
        state->XtX[axis][i] += scaledSample * scaledSample;
        state->XtX[3][i] += scaledSample * scaledSample;
    }
    state->XtX[axis][3] += 1;
    state->XtY[axis] += 1;
    state->XtY[3] += 1;
}

static void sensorCalibration_gaussLR(float mat[4][4])
{
    uint8_t n = 4;
    int i, j, k;
    for(i = 0; i < 4; i++){
        // Determine R
        for(j = i; j < 4; j++){
            for(k = 0; k < i; k++){
                mat[i][j] -= mat[i][k] * mat[k][j];
            }
        }
        // Determine L
        for(j = i + 1; j < n; j++){
            for(k = 0; k < i; k++){
                mat[j][i] -= mat[j][k] * mat[k][i];
            }
            mat[j][i] /= mat[i][i];
        }
    }
}

void sensorCalibration_ForwardSubstitution(float LR[4][4], float y[4], float b[4])
{
    int i, k;
    for(i = 0; i < 4; ++i){
        y[i] = b[i];
        for(k = 0; k < i; ++k){
            y[i] -= LR[i][k] * y[k];
        }
        //y[i] /= MAT_ELEM_AT(LR,i,i); //Do not use, LR(i,i) is 1 anyways and not stored in this matrix
    }
}

void sensorCalibration_BackwardSubstitution(float LR[4][4], float x[4], float y[4])
{
    int i, k;
    for(i = 3 ; i >= 0; --i){
        x[i] = y[i];
        for(k = i + 1; k < 4; ++k){
            x[i] -= LR[i][k] * x[k];
        }
        x[i] /= LR[i][i];
    }
}

// solve linear equation
// https://en.wikipedia.org/wiki/Gaussian_elimination
static void sensorCalibration_SolveLGS(float A[4][4], float x[4], float b[4])
{
    int i;
    float y[4];
    sensorCalibration_gaussLR(A);
    for(i = 0; i < 4; ++i){
        y[i] = 0;
    }
    sensorCalibration_ForwardSubstitution(A, y, b);
    sensorCalibration_BackwardSubstitution(A, x, y);
}

bool sensorCalibrationValidateResult(const float result[3])
{
    // Validate that result is not INF and not NAN
    for(int i = 0; i < 3; i++){
        if(isnan(result[i]) && isinf(result[i])){
            return false;
        }
    }
    return true;
}

bool sensorCalibrationSolveForOffset(sensorCalibrationState_t * state, float result[3])
{
    float beta[4];
    sensorCalibration_SolveLGS(state->XtX, beta, state->XtY);
    for(int i = 0; i < 3; i++){
        result[i] = beta[i] / 2;
    }
    return sensorCalibrationValidateResult(result);
}

bool sensorCalibrationSolveForScale(sensorCalibrationState_t * state, float result[3])
{
    float beta[4];
    sensorCalibration_SolveLGS(state->XtX, beta, state->XtY);
    for(int i = 0; i < 3; i++){
        result[i] = sqrtf(beta[i]);
    }
    return sensorCalibrationValidateResult(result);
}

// mag_t mag;                   // mag access functions
// PG_RESET_TEMPLATE(compassConfig_t, compassConfig,
//     .mag_align = SETTING_ALIGN_MAG_DEFAULT,
//     .mag_hardware = SETTING_MAG_HARDWARE_DEFAULT,
//     .mag_declination = SETTING_MAG_DECLINATION_DEFAULT,
// #ifdef USE_DUAL_MAG
//     .mag_to_use = SETTING_MAG_TO_USE_DEFAULT,
// #endif
//     .magCalibrationTimeLimit = SETTING_MAG_CALIBRATION_TIME_DEFAULT,
//     .rollDeciDegrees = SETTING_ALIGN_MAG_ROLL_DEFAULT,
//     .pitchDeciDegrees = SETTING_ALIGN_MAG_PITCH_DEFAULT,
//     .yawDeciDegrees = SETTING_ALIGN_MAG_YAW_DEFAULT,
//     .magGain = {SETTING_MAGGAIN_X_DEFAULT, SETTING_MAGGAIN_Y_DEFAULT, SETTING_MAGGAIN_Z_DEFAULT},
// );

static bool magUpdatedAtLeastOnce = false;

bool compassDetect(magDev_t *dev, magSensor_e magHardwareToUse)
{
    magSensor_e magHardware = MAG_NONE;
    requestedSensors[SENSOR_INDEX_MAG] = magHardwareToUse;

    dev->magAlign.useExternal = false;
    dev->magAlign.onBoard = ALIGN_DEFAULT;

    switch (magHardwareToUse) {
    case MAG_AUTODETECT:
        FALLTHROUGH;

    case MAG_QMC5883:
#ifdef USE_MAG_QMC5883
        if (qmc5883Detect(dev)) {
            magHardware = MAG_QMC5883;
            break;
        }
#endif
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_HMC5883:
#ifdef USE_MAG_HMC5883
        if (hmc5883lDetect(dev)) {
            magHardware = MAG_HMC5883;
            break;
        }
#endif
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_AK8975:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_AK8963:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_MAG3110:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_IST8310:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_IST8308:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_MPU9250:
        FALLTHROUGH;

    case MAG_LIS3MDL:

        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_MSP:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_RM3100:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_VCM5883:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_MLX90393:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_FAKE:
        /* If we are asked for a specific sensor - break out, otherwise - fall through and continue */
        if (magHardwareToUse != MAG_AUTODETECT) {
            break;
        }
        FALLTHROUGH;

    case MAG_NONE:
        magHardware = MAG_NONE;
        break;
    }

    if (magHardware == MAG_NONE) {
        sensorsClear(SENSOR_MAG);
        return false;
    }

    detectedSensors[SENSOR_INDEX_MAG] = magHardware;
    sensorsSet(SENSOR_MAG);
    return true;
}

bool compassInit(void)
{
#ifdef USE_DUAL_MAG
    mag.dev.magSensorToUse = compassConfig()->mag_to_use;
#else
    mag.dev.magSensorToUse = 0;
#endif

    if (!compassDetect(&mag.dev, compassConfig()->mag_hardware)) {
        return false;
    }
    // initialize and calibration. turn on led during mag calibration (calibration routine blinks it)
    LED1_ON;
    const bool ret = mag.dev.init(&mag.dev);
    LED1_OFF;

    if (!ret) {
        sensorsClear(SENSOR_MAG);
    }

    if (compassConfig()->rollDeciDegrees != 0 ||
        compassConfig()->pitchDeciDegrees != 0 ||
        compassConfig()->yawDeciDegrees != 0) {

        // Externally aligned compass
        mag.dev.magAlign.useExternal = true;

        fp_angles_t compassAngles = {
             .angles.roll = DECIDEGREES_TO_RADIANS(compassConfig()->rollDeciDegrees),
             .angles.pitch = DECIDEGREES_TO_RADIANS(compassConfig()->pitchDeciDegrees),
             .angles.yaw = DECIDEGREES_TO_RADIANS(compassConfig()->yawDeciDegrees),
        };
        rotationMatrixFromAngles(&mag.dev.magAlign.externalRotation, &compassAngles);
    } else {
        mag.dev.magAlign.useExternal = false;
        if (compassConfig()->mag_align != ALIGN_DEFAULT) {
            mag.dev.magAlign.onBoard = compassConfig()->mag_align;
        } else {
            mag.dev.magAlign.onBoard = CW270_DEG_FLIP;  // The most popular default is 270FLIP for external mags
        }
    }

    return ret;
}

bool compassIsHealthy(void)
{
    return (mag.magADC[X] != 0) || (mag.magADC[Y] != 0) || (mag.magADC[Z] != 0);
}

bool compassIsReady(void)
{
    return magUpdatedAtLeastOnce;
}

bool compassIsCalibrationComplete(void)
{
    if (STATE(COMPASS_CALIBRATED)) {
        return true;
    }
    else {
        return false;
    }
}

void compassUpdate(timeUs_t currentTimeUs)
{
    static sensorCalibrationState_t calState;
    static timeUs_t calStartedAt = 0;
    static int16_t magPrev[XYZ_AXIS_COUNT];
    static int magAxisDeviation[XYZ_AXIS_COUNT];

    // Check magZero
    if(
        compassConfig()->magZero.raw[X] == 0 && compassConfig()->magZero.raw[Y] == 0 && compassConfig()->magZero.raw[Z] == 0 &&
        compassConfig()->magGain[X] == 1024 && compassConfig()->magGain[Y] == 1024 && compassConfig()->magGain[Z] == 1024  
    ){
        DISABLE_STATE(COMPASS_CALIBRATED);
    }
    else {
        ENABLE_STATE(COMPASS_CALIBRATED);
    }

    if(!mag.dev.read(&mag.dev)){
        mag.magADC[X] = 0;
        mag.magADC[Y] = 0;
        mag.magADC[Z] = 0;
        return;
    }

    for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
        mag.magADC[axis] = mag.dev.magADCRaw[axis];  // int32_t copy to work with
    }

    if(STATE(CALIBRATE_MAG)){
        calStartedAt = currentTimeUs; // 记录开始校准采集时间
        for (int axis = 0; axis < 3; axis++) {
            compassConfigMutable()->magZero.raw[axis] = 0;
            compassConfigMutable()->magGain[axis] = 1024;
            magPrev[axis] = 0;
            magAxisDeviation[axis] = 0;  // Gain is based on the biggest absolute deviation from the mag zero point. Gain computation starts at 0
        }
        beeper(BEEPER_ACTION_SUCCESS);
        sensorCalibrationResetState(&calState);
        DISABLE_STATE(CALIBRATE_MAG);
    }

    if(calStartedAt != 0){ // 开始采集校准数据
        if((currentTimeUs - calStartedAt) < (compassConfig()->magCalibrationTimeLimit * 1000000)){
            LED0_TOGGLE;
            float diffMag = 0;
            float avgMag = 0;
            for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
                diffMag += (mag.magADC[axis] - magPrev[axis]) * (mag.magADC[axis] - magPrev[axis]);
                avgMag += (mag.magADC[axis] + magPrev[axis]) * (mag.magADC[axis] + magPrev[axis]) / 4.0f;
                // Find the biggest sample deviation together with sample' sign
                if(ABS(mag.magADC[axis]) > ABS(magAxisDeviation[axis])){
                    magAxisDeviation[axis] = mag.magADC[axis];
                }
            }
            // sqrtf(diffMag / avgMag) is a rough approximation of tangent of angle between magADC and magPrev. tan(8 deg) = 0.14
            if((avgMag > 0.01f) && ((diffMag / avgMag) > (0.14f * 0.14f))){
                sensorCalibrationPushSampleForOffsetCalculation(&calState, mag.magADC);
                for(int axis = 0; axis < 3; axis++){
                    magPrev[axis] = mag.magADC[axis];
                }
            }
        }else{ // 校准采集时间结束 开始求解偏置
            float magZerof[3];
            sensorCalibrationSolveForOffset(&calState, magZerof);
            for(int axis = 0; axis < 3; axis++){
                compassConfigMutable()->magZero.raw[axis] = lrintf(magZerof[axis]);
            }
            /*
             * Scale calibration
             * We use max absolute value of each axis as scale calibration with constant 1024 as base
             * It is dirty, but worth checking if this will solve the problem of changing mag vector when UAV is tilted
             */
            for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
                compassConfigMutable()->magGain[axis] = ABS(magAxisDeviation[axis] - compassConfig()->magZero.raw[axis]);
            }
            calStartedAt = 0;
            saveConfigAndNotify();
        }
    }
    else{
        for(int axis = 0; axis < XYZ_AXIS_COUNT; axis++){
            mag.magADC[axis] = (mag.magADC[axis] - compassConfig()->magZero.raw[axis]) * 1024 / compassConfig()->magGain[axis];
        }
    }

    if(mag.dev.magAlign.useExternal){
        const fpVector3_t v = {
            .x = mag.magADC[X],
            .y = mag.magADC[Y],
            .z = mag.magADC[Z],
         };
        fpVector3_t rotated;
        rotationMatrixRotateVector(&rotated, &v, &mag.dev.magAlign.externalRotation);
        applyTailSitterAlignment(&rotated);
         mag.magADC[X] = rotated.x;
         mag.magADC[Y] = rotated.y;
         mag.magADC[Z] = rotated.z;
    }else{
        // On-board compass
        applySensorAlignment(mag.magADC, mag.magADC, mag.dev.magAlign.onBoard);
        applyBoardAlignment(mag.magADC);
    }
    magUpdatedAtLeastOnce = true;
}
