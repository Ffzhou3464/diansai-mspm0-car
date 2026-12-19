#ifdef IMU_CAL_PROTOCOL_TEST
#include "imu660rb_calibration_protocol.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static unsigned char slots[2][96]; static int fail_write, moving, stalled, writes;
static char output[512];
static int bad_id, bus_error;
static bool ignore_config_write, invalid_status, invalid_burst;
static bool zero_burst;
static bool upside_down;
static int16_t gyro_z_counts;
static bool noisy_gyro_z, noisy_accel_y;
static int16_t accel_y_override, accel_z_override;
static bool simulate_startup, startup_frame_pending;
static bool simulate_hw_ts;
static uint32_t hw_ts_ticks;
static uint32_t settle_wait_ms;
static unsigned burst_reads;
static uint8_t registers[0x80];
static int send_line(void *c,const char *s,size_t n) {(void)c; assert(n<sizeof output);memcpy(output,s,n);output[n]=0;return 0;}
static void delay(uint32_t n)
{
    if (simulate_startup && startup_frame_pending) settle_wait_ms += n;
}
static int32_t wr(void *h, uint8_t reg, const uint8_t *data, uint16_t length)
{
    (void)h;
    assert(length == 1 && reg < sizeof registers);
    if (reg == 0x12 && (data[0] & 1U)) {
        memset(registers, 0, sizeof registers); /* SW_RESET self-clears. */
        registers[0x12] = 0x04; /* IF_INC defaults enabled. */
    } else if (!(ignore_config_write && reg == 0x10)) {
        registers[reg] = data[0];
        if (simulate_startup && reg == 0x11 && (data[0] & 0xf0U)) {
            startup_frame_pending = true;
        }
    }
    return 0;
}
static int32_t rd(void *h, uint8_t reg, uint8_t *data, uint16_t length)
{
    (void)h;
    if (bus_error) return -1;
    assert((size_t)reg + length <= sizeof registers);
    memcpy(data, registers + reg, length);
    if (reg == 0x0f) data[0] = bad_id ? 0 : 0x6b;
    if (reg == 0x1e) data[0] = invalid_status ? 0xff : (stalled ? 0 : 3);
    if (reg == 0x20) {
        ++burst_reads;
        if (invalid_burst) memset(data, 0xff, length);
        else if (zero_burst) memset(data, 0, length);
        else {
            data[2] = moving ? 0xff : 10; data[3] = moving ? 0x7f : 0;
            const int sign = (burst_reads & 1U) ? -1 : 1;
            const uint16_t gz = (uint16_t)(2 * gyro_z_counts + (noisy_gyro_z ? 40 * sign : 0));
            data[6] = (uint8_t)gz;
            data[7] = (uint8_t)(gz >> 8);
            const uint16_t ay = (uint16_t)(noisy_accel_y ? 600 * sign : 2 * accel_y_override);
            data[10] = (uint8_t)ay;
            data[11] = (uint8_t)(ay >> 8);
            const uint16_t az = (uint16_t)(accel_z_override ? 2 * accel_z_override : (upside_down ? -8197 : 8197));
            data[12] = (uint8_t)az;
            data[13] = (uint8_t)(az >> 8);
            if (startup_frame_pending) {
                assert(settle_wait_ms >= 150);
                /* A large latched pulse must not enter telemetry or integration. */
                data[6] = 0x70;
                data[7] = 0x17;
                startup_frame_pending = false;
            }
        }
    }
    if (reg == 0x40 && length == 3 && simulate_hw_ts) {
        data[0] = (uint8_t)(hw_ts_ticks & 0xFFU);
        data[1] = (uint8_t)((hw_ts_ticks >> 8) & 0xFFU);
        data[2] = (uint8_t)((hw_ts_ticks >> 16) & 0xFFU);
    }
    return 0;
}
static int32_t sr(void*h,uint32_t s,void*d,uint32_t n) {(void)h;memcpy(d,slots[s],n);return 0;}
static int32_t sw(void*h,uint32_t s,const void*d,uint32_t n) {(void)h;++writes;if(fail_write)return -1;memcpy(slots[s],d,n);return 0;}
static void command(ImuCalProtocol*p,const char*s,uint32_t now) {imu_cal_protocol_receive(p,(const uint8_t*)s,strlen(s),now);}
static void run(ImuCalProtocol*p,uint32_t start) {
    for(uint32_t t=start;t<start+60100000U;t+=2404U) {
        imu660rb_poll(p->imu,t,true);imu_cal_protocol_update(p,t);
    }
}
int main(void) {
    ImuPort port={.bus={wr,rd,0},.delay_ms=delay,.storage_read=sr,.storage_write=sw};
    Imu660rb imu,reboot;ImuCalProtocol p;memset(slots,255,sizeof slots);
    assert(imu660rb_init(&imu,&port)==0);assert(!imu.calibrated);
    assert(registers[0x10] == 0x6a && registers[0x11] == 0x64 &&
           (registers[0x17] & 0xe4U) == 0x20U && (registers[0x19] & 0x20U) == 0x20U &&
           IMU660RB_CAL_DEFAULT_MS == 60000U);
    for (unsigned i = 0; i < 3U; ++i) assert(imu.attitude_integral[i] == 0.0f);
    imu_cal_protocol_init(&p,&imu,send_line,0);
    command(&p,"\r\n",0);assert(output[0]=='\0');
    command(&p,"\n",0);assert(output[0]=='\0');
    command(&p,"ICAL,STA",0);assert(!p.active);
    command(&p,"RT,1,60000\r\n",0);assert(p.active);
    run(&p,0);assert(imu.calibration_state==IMU_CAL_SAVED && writes==1);
    assert(strstr(output,"RESULT,1,SAVED,1,0,0"));
    command(&p,"ICAL,START,1,60000\r\n",2200000);assert(writes==1 && !p.active);
    simulate_startup = true;
    unsigned startup_bursts = burst_reads;
    assert(imu660rb_init(&reboot,&port)==0 && reboot.calibration_loaded);
    assert(settle_wait_ms == 150 && burst_reads == startup_bursts + 1);
    assert(!startup_frame_pending && reboot.samples == 0 && !reboot.reference_started);
    simulate_startup = false;
    upside_down = true;
    assert(imu660rb_poll(&reboot, 0, true) == IMU_NEW_SAMPLE && reboot.attitude_valid);
    assert(fabsf(reboot.gyro_raw_dps[2]) < 0.001f);
    assert(fabsf(reboot.roll_deg) < 0.001f && fabsf(reboot.pitch_deg) < 0.001f &&
           fabsf(reboot.yaw_deg) < 0.001f);
    /* A downward-facing module has its sensor Z opposite world up. */
    gyro_z_counts = -1000;
    for (uint32_t t = 2500; t <= 1000000; t += 2500)
        assert(imu660rb_poll(&reboot, t, true) == IMU_NEW_SAMPLE);
    assert(reboot.yaw_deg > 34.0f && reboot.yaw_deg < 36.0f);
    assert(fabsf(reboot.roll_deg) < 0.01f && fabsf(reboot.pitch_deg) < 0.01f);
    gyro_z_counts = 0;
    assert(imu660rb_poll(&reboot, 1002500, true) == IMU_NEW_SAMPLE);
    float yaw_before_calibration = reboot.yaw_deg;
    assert(imu660rb_start_calibration(&reboot, 1002500, 0) == IMU_OK);
    for (uint32_t t = 1005000; t <= 61100000; t += 2404)
        (void)imu660rb_poll(&reboot, t, true);
    assert(reboot.calibration_state == IMU_CAL_SAVED && writes == 1);
    assert(fabsf(reboot.yaw_deg - yaw_before_calibration) < 0.2f);
    upside_down = false;
    ImuCalibration old=imu.cal;
    command(&p,"ICAL,START,2\n",3000000); moving=1;run(&p,3000000);moving=0;
    assert(imu.calibration_state==IMU_CAL_MOTION && writes==1);
    command(&p,"ICAL,START,3\n",6000000);command(&p,"ICAL,CANCEL,4,3\n",6000001);
    imu_cal_protocol_update(&p,6000001);assert(imu.calibration_state==IMU_CAL_CANCELLED && writes==1);
    fail_write=1;command(&p,"ICAL,START,5\n",7000000);
    /* Use a different stationary bias so persist cannot skip an identical record. */
    imu.cal.gyro_bias[0]=0.5f;old=imu.cal;run(&p,7000000);
    /* Stored candidate matches the first record: no write needed, already verified. */
    assert(imu.calibration_state==IMU_CAL_SAVED);
    /* Force storage record to be absent so the next save actually fails. */
    memset(slots,255,sizeof slots);command(&p,"ICAL,START,6\n",10000000);old=imu.cal;run(&p,10000000);
    assert(imu.calibration_state==IMU_CAL_SAVE_FAILED && !memcmp(&old,&imu.cal,sizeof old));
    stalled=1;command(&p,"ICAL,START,7\n",13000000);
    imu660rb_poll(&imu,255000001,true);imu_cal_protocol_update(&p,255000001);
    assert(imu.calibration_state==IMU_CAL_TIMEOUT);
    bad_id=1;
    assert(imu660rb_init(&reboot,&port)==IMU_ERR_ID);
    assert(reboot.storage_status==IMU_ERR_STORAGE_UNKNOWN);
    imu_cal_protocol_init(&p,&reboot,send_line,0);
    imu_cal_protocol_set_init_result(&p,IMU_ERR_ID);
    command(&p,"ICAL,STATUS,1\n",0);
    assert(strstr(output,"IDLE,0,0,-10") && strstr(output,"IERR,1,1,1002,-3"));
    command(&p,"ICAL,START,2,60000\n",0);
    assert(strstr(output,"START,E1002"));
    bad_id=0;bus_error=1;
    assert(imu660rb_init(&reboot,&port)==IMU_ERR_IO);
    imu_cal_protocol_set_init_result(&p,IMU_ERR_IO);
    command(&p,"ICAL,START,3,60000\n",0);
    assert(strstr(output,"START,E1001") && strstr(output,"IERR,1,3,1001,-1"));
    /* Command regression uses the actual driver; no substitute start/cancel. */
    bus_error=bad_id=stalled=fail_write=0;
    memset(slots,255,sizeof slots);
    assert(imu660rb_init(&imu,&port)==IMU_OK);
    imu_cal_protocol_init(&p,&imu,send_line,0);
    command(&p,"ICAL,STATUS,1\n",100);
    assert(strstr(output,"IDLE") && strstr(output,"IERR,1,1,1102,-6"));
    command(&p,"ICAL,START,2,60000\n",200);
    assert(strstr(output,"START,ACCEPTED") && p.active);
    command(&p,"ICAL,START,2,60000\n",400);
    assert(imu.calibration_started_us==200); /* Retry must not restart. */
    command(&p,"ICAL,START,3\n",500); assert(strstr(output,"E2001"));
    /* Verify the real driver's collected sample count is used for progress. */
    for(uint32_t t=200;t<250200;t+=2404) imu660rb_poll(&imu,t,true);
    imu_cal_protocol_update(&p,250200);
    assert(strstr(output,"PROGRESS,2,SAMPLING") && imu.calibration_samples>0);
    assert(strstr(output,",24960,250,2"));
    command(&p,"ICAL,CANCEL,4,2\n",300000); assert(strstr(output,"ACCEPTED"));
    imu_cal_protocol_update(&p,300000);
    assert(strstr(output,"RESULT,2,CANCELLED") && strstr(output,"IERR,1,2,3003,0"));
    command(&p,"ICAL,START,2,60000\n",300000); assert(strstr(output,"E2003"));
    command(&p,"ICAL,STATUS,5\n",300000); assert(strstr(output,"STATUS,5,CANCELLED"));
    command(&p,"ICAL,START,6,499\n",300000); assert(strstr(output,"E2008"));
    command(&p,"ICAL,XYZ,7\n",300000); assert(strstr(output,"E2004"));
    command(&p,"garbage\n",300000); assert(strstr(output,"E2005"));
    char huge[110];memset(huge,'x',sizeof huge);huge[109]='\n';
    imu_cal_protocol_receive(&p,(const uint8_t*)huge,sizeof huge,300000);
    assert(strstr(output,"E2006"));
    command(&p,"ICAL,STATUS,8\n",300000); assert(strstr(output,"STATUS,8,CANCELLED"));
    p.motor_running=true;
    command(&p,"ICAL,START,9,60000\r\n",300001);
    assert(strstr(output,"ICAL,ACK,9,START,E2009") && strstr(output,"IERR,1,9,2009,0") && !p.active);
    p.motor_running=false;
    command(&p,"ICAL,START,10,60000\n",300002);
    assert(strstr(output,"ICAL,ACK,10,START,ACCEPTED") && p.active);
    assert(imu_cal_error_from_result(IMU_ERR_STORAGE_UNKNOWN)==IMU_E_STORAGE_UNKNOWN);

    ignore_config_write = true;
    assert(imu660rb_init(&reboot, &port) == IMU_ERR_IO && !reboot.ready);
    ignore_config_write = false;
    assert(imu660rb_init(&reboot, &port) == IMU_OK && reboot.ready);
    assert(imu660rb_start_calibration(&reboot, 0, 0) == IMU_OK);
    imu_cal_protocol_init(&p, &reboot, send_line, 0);
    unsigned reads = burst_reads;
    invalid_status = true;
    int result = imu660rb_poll(&reboot, 0, true);
    imu_cal_protocol_note_sample(&p, result);
    assert(result == IMU_ERR_IO && burst_reads == reads);
    command(&p, "ICAL,STATUS,1\n", 0);
    assert(strstr(output, "IERR,1,1,1001,-1"));
    invalid_status = false;
    invalid_burst = true;
    assert(imu660rb_poll(&reboot, 2500, true) == IMU_ERR_IO);
    assert(burst_reads == reads + 1 && reboot.io_errors == 2);
    assert(reboot.samples == 0 && reboot.calibration_samples == 0);
    assert(reboot.calibration_state == IMU_CAL_SAMPLING && !reboot.attitude_valid);
    char frame[160];
    assert(imu660rb_format_telemetry(&reboot, 0, frame, sizeof frame) == 0);
    invalid_burst = false;
    zero_burst = true;
    assert(imu660rb_poll(&reboot, 5000, true) == IMU_ERR_IO);
    assert(reboot.samples == 0 && reboot.calibration_samples == 0);
    zero_burst = false;
    assert(imu660rb_poll(&reboot, 7500, true) == IMU_NEW_SAMPLE);
    assert(reboot.samples == 1 && reboot.calibration_samples == 1);
    assert(reboot.reference_started && !reboot.attitude_valid);

    /* Uncalibrated steady bias is accepted. Noise around that same bias is not. */
    memset(slots, 255, sizeof slots);
    assert(imu660rb_init(&imu, &port) == IMU_OK && !imu.calibrated);
    imu_cal_protocol_init(&p, &imu, send_line, 0);
    gyro_z_counts = 120; /* +4.2 degrees/s constant sensor bias. */
    noisy_gyro_z = true;
    command(&p, "ICAL,START,1,60000\n", 0);
    run(&p, 0);
    assert(imu.calibration_samples >= 24960 && !imu.calibrated);
    assert(strstr(output, "IERR,1,1,3001,33\n"));
    noisy_gyro_z = false;
    noisy_accel_y = true;
    command(&p, "ICAL,START,2,60000\n", 61000000U);
    run(&p, 61000000U);
    assert(imu.calibration_samples >= 24960 && !imu.calibrated);
    assert(strstr(output, "IERR,1,2,3001,42\n"));
    noisy_accel_y = false;
    command(&p, "ICAL,START,3,60000\n", 122000000U);
    run(&p, 122000000U);
    assert(imu.calibrated && fabsf(imu.cal.gyro_bias[2] - 4.2f) < 0.001f);
    assert(strstr(output, "RESULT,3,SAVED,1,0,0"));
    /* An observed 1.052 g excursion is ignored with its same-frame gyro. */
    memset(slots, 255, sizeof slots);
    assert(imu660rb_init(&imu, &port) == IMU_OK);
    imu_cal_protocol_init(&p, &imu, send_line, 0);
    command(&p, "ICAL,START,1,60000\n", 0);
    accel_z_override = 4310;
    gyro_z_counts = 200; /* 7 dps, below the gross-motion cutoff. */
    assert(imu660rb_poll(&imu, 0, true) == IMU_NEW_SAMPLE);
    assert(imu.calibration_samples == 0 && imu.calibration_gravity_drops == 1);
    assert(imu.calibration_state == IMU_CAL_SAMPLING);
    accel_z_override = 0;
    gyro_z_counts = 120;
    run(&p, 2404);
    assert(imu.calibration_state == IMU_CAL_SAVED && imu.calibration_gravity_drops == 1);
    assert(fabsf(imu.cal.gyro_bias[2] - 4.2f) < 0.001f);

    const uint32_t start = 62000000U;
    assert(imu660rb_start_calibration(&imu, start, 0) == IMU_OK);
    accel_z_override = 4310;
    for (uint32_t t = start; t < start + 7500U; t += 2500U)
        (void)imu660rb_poll(&imu, t, true);
    assert(imu.calibration_state == IMU_CAL_MOTION);
    assert(imu.calibration_motion_detail == IMU_CAL_MOTION_GRAVITY);
    assert(imu.calibration_samples == 0 && imu.calibration_gravity_drops == 3);

    assert(imu660rb_start_calibration(&imu, start + 10000U, 0) == IMU_OK);
    for (uint32_t i = 0; i <= 8; ++i) {
        uint32_t t = start + 10000U + i * 5000U;
        accel_z_override = 4310;
        (void)imu660rb_poll(&imu, t, true);
        accel_z_override = 0;
        (void)imu660rb_poll(&imu, t + 2500U, true);
    }
    assert(imu.calibration_state == IMU_CAL_MOTION);
    assert(imu.calibration_motion_detail == IMU_CAL_MOTION_GRAVITY);
    assert(imu.calibration_samples == 8 && imu.calibration_gravity_drops == 9);

    /* Compare identical samples with and without a valid stationary hint.
     * The stored bench bias is 4.2 dps; one LSB every five frames adds
     * a 0.007 dps residual, about 0.42 degrees per minute untreated. */
    Imu660rb baseline;
    assert(imu660rb_init(&imu, &port) == IMU_OK && imu.calibration_loaded);
    assert(imu660rb_init(&baseline, &port) == IMU_OK && baseline.calibration_loaded);
    for (uint32_t i = 0; i <= 24000U; ++i) {
        uint32_t t = i * 2500U;
        gyro_z_counts = (int16_t)(120 + (i % 5U == 0U));
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
        assert(imu660rb_poll(&baseline, t, true) == IMU_NEW_SAMPLE);
    }
    assert(baseline.yaw_deg >= 0.40f && baseline.yaw_deg < 0.44f);
    assert(fabsf(imu.yaw_deg) < 0.04f);
    const float learned = imu.runtime_gyro_trim_dps[2];
    assert(learned > 0.006f && learned < 0.008f);

    /* Stale external feedback disables learning. A slow but real turn
     * keeps integrating even though it is well below 0.5 dps. */
    const float yaw_at_rest = imu.yaw_deg;
    gyro_z_counts = 123; /* +0.105 dps after Flash bias compensation. */
    for (uint32_t t = 60002500U; t <= 65000000U; t += 2500U)
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    assert(imu.runtime_gyro_trim_dps[2] - learned < 0.01f);
    assert(imu.yaw_deg - yaw_at_rest > 0.46f);
    const float frozen = imu.runtime_gyro_trim_dps[2];
    imu660rb_set_stationary_hint(&imu, 65000000U, false);
    const float yaw_before_turn = imu.yaw_deg;
    gyro_z_counts = 1120; /* 35 dps turn. */
    for (uint32_t t = 65002500U; t <= 66000000U; t += 2500U)
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    assert(imu.runtime_gyro_trim_dps[2] == frozen);
    assert(imu.yaw_deg - yaw_before_turn > 34.8f && imu.yaw_deg - yaw_before_turn < 35.1f);

    /* The enlarged runtime trim range absorbs a stationary thermal residual. */
    assert(imu660rb_init(&imu, &port) == IMU_OK && imu.calibration_loaded);
    memset(imu.cal.gyro_bias, 0, sizeof imu.cal.gyro_bias);
    gyro_z_counts = 5; /* 0.175 dps, above the old 0.03 dps trim limit. */
    for (uint32_t i = 0; i < 2400U; ++i) {
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, i * 2500U, true);
        assert(imu660rb_poll(&imu, i * 2500U, true) == IMU_NEW_SAMPLE);
    }
    assert(imu.runtime_gyro_trim_dps[2] > 0.15f &&
           imu.runtime_gyro_trim_dps[2] <= 0.20f);

    /* A fresh encoder standstill hint locks static yaw, but actual rotation releases it immediately. */
    assert(imu660rb_init(&imu, &port) == IMU_OK && imu.calibration_loaded);
    gyro_z_counts = 120;
    for (uint32_t i = 0; i < 800U; ++i) {
        uint32_t now = i * 2500U;
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, now, true);
        assert(imu660rb_poll(&imu, now, true) == IMU_NEW_SAMPLE);
    }
    const float locked_yaw = imu.yaw_deg;
    assert(fabsf(locked_yaw) < 0.02f);
    gyro_z_counts = 1120;
    for (uint32_t i = 800U; i < 808U; ++i) {
        uint32_t now = i * 2500U;
        imu660rb_set_stationary_hint(&imu, now, true);
        assert(imu660rb_poll(&imu, now, true) == IMU_NEW_SAMPLE);
    }
    assert(imu.yaw_deg - locked_yaw > 0.3f);

    /* Large gyro/centrifugal acceleration downweights Mahony feedback and pauses I. */
    assert(imu660rb_init(&imu, &port) == IMU_OK && imu.calibration_loaded);
    gyro_z_counts = 120;
    accel_y_override = 0;
    assert(imu660rb_poll(&imu, 0U, true) == IMU_NEW_SAMPLE);
    gyro_z_counts = 450; /* >10 dps corrected angular rate. */
    accel_y_override = 1000; /* Norm remains near 1 g and gravity direction within 20 degrees. */
    for (uint32_t i = 1U; i <= 100U; ++i)
        assert(imu660rb_poll(&imu, i * 2500U, true) == IMU_NEW_SAMPLE);
    assert(imu.attitude_integral[0] == 0.0f && imu.attitude_integral[1] == 0.0f &&
           imu.attitude_integral[2] == 0.0f);
    assert(imu.yaw_deg > 2.0f && imu.yaw_deg < 4.0f);
    accel_y_override = 0;

    /* Simulate stationary gyro noise, then check output on the first
     * moving sample and through a slow turn. */
    assert(imu660rb_init(&imu, &port) == IMU_OK && imu.calibration_loaded);
    float fast_energy = 0;
    float smooth_energy = 0;
    uint32_t t = 0;
    for (uint32_t i = 0; i < 1200U; ++i, t += 2500U) {
        gyro_z_counts = (i / 8U) % 2U ? 116 : 124;
        if (i % 32U == 0U) gyro_z_counts = 138; /* A single 0.63 dps sample. */
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
        if (i >= 600U) {
            assert(imu.gyro_telemetry_smoothed);
            fast_energy += imu.gyro_dps[2] * imu.gyro_dps[2];
            smooth_energy += imu.gyro_telemetry_dps[2] * imu.gyro_telemetry_dps[2];
        }
    }
    assert(fast_energy > 1.0f && smooth_energy < fast_energy * 0.04f);
    assert(fabsf(imu.runtime_gyro_trim_dps[2]) <= 0.80f);
    float gx, gy, gz;
    assert(imu660rb_format_telemetry(&imu, 1, frame, sizeof frame) > 0);
    assert(sscanf(frame, "IMU,%*u,%*u,%*f,%*f,%*f,%f,%f,%f", &gx, &gy, &gz) == 3);
    assert(fabsf(gz - imu.gyro_telemetry_dps[2]) <= 0.00051f);

    /* An acceleration-only impulse must not expose the fast gyro output
     * while encoder feedback still confirms chassis standstill. */
    accel_z_override = 4650;
    gyro_z_counts = 128;
    for (uint32_t i = 0; i < 12U; ++i, t += 2500U) {
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
        assert(imu.gyro_telemetry_smoothed);
        if (i >= 2U) assert(imu.gravity_quiet_s == 0);
    }
    assert(imu.gyro_dps[2] > 0.25f && fabsf(imu.gyro_telemetry_dps[2]) < 0.05f);
    accel_z_override = 0;

    /* A 60 ms, 1.2 dps vibration stays smoothed. The same rate
     * sustained in one direction exits smoothing within 125 ms. */
    gyro_z_counts = 154;
    for (uint32_t i = 0; i < 24U; ++i, t += 2500U) {
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
        assert(imu.gyro_telemetry_smoothed);
    }
    assert(fabsf(imu.gyro_telemetry_dps[2]) < 0.36f);
    for (uint32_t i = 24U; i < 50U; ++i, t += 2500U) {
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    assert(!imu.gyro_telemetry_smoothed);
    gyro_z_counts = 120;
    for (uint32_t i = 0; i < 100U; ++i, t += 2500U) {
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    assert(imu.gyro_telemetry_smoothed);

    /* A single gyro excursion and one gravity excursion preserve the
     * established smoothing state; subsequent good samples clear debounce. */
    gyro_z_counts = 220;
    imu660rb_set_stationary_hint(&imu, t, true);
    assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    assert(imu.gyro_telemetry_smoothed && imu.telemetry_spike_frames == 1);
    t += 2500U;
    gyro_z_counts = 120;
    assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    assert(imu.gyro_telemetry_smoothed && imu.telemetry_spike_frames == 0);
    float quiet_before = imu.gravity_quiet_s;
    t += 2500U;
    accel_z_override = 4650;
    assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    assert(imu.gravity_quiet_s == quiet_before && imu.gravity_bad_frames == 1);
    t += 2500U;
    accel_z_override = 0;
    assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    assert(imu.gravity_bad_frames == 0);

    t += 2500U;
    gyro_z_counts = 1120;
    imu660rb_set_stationary_hint(&imu, t, true);
    assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    assert(imu.gyro_telemetry_smoothed);
    t += 2500U;
    assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    t += 2500U;
    assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    assert(!imu.gyro_telemetry_smoothed && imu.gyro_dps[2] > 8.0f);
    assert(imu660rb_format_telemetry(&imu, 2, frame, sizeof frame) > 0);
    assert(sscanf(frame, "IMU,%*u,%*u,%*f,%*f,%*f,%f,%f,%f", &gx, &gy, &gz) == 3);
    assert(fabsf(gz - imu.gyro_dps[2]) <= 0.00051f);

    gyro_z_counts = 120;
    for (uint32_t i = 0; i < 400U; ++i) {
        t += 2500U;
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    assert(imu.gyro_telemetry_smoothed);
    gyro_z_counts = 123;
    imu660rb_set_stationary_hint(&imu, t, false);
    assert(!imu.gyro_telemetry_smoothed);
    for (uint32_t i = 0; i < 40U; ++i) {
        t += 2500U;
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    assert(fabsf(imu.gyro_dps[2] - (0.105f - imu.runtime_gyro_trim_dps[2])) < 0.001f);

    /* Rotate off zero, then inject a sample gap and a consecutive failed
     * SPI read. The latter must not overwrite the first diagnostic. */
    gyro_z_counts = 1120;
    for (uint32_t i = 0; i < 300U; ++i) {
        t += 2500U;
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    imu660rb_update_euler(&imu);
    float saved_yaw = imu.yaw_deg, saved_continuous_yaw = imu.yaw_continuous_deg;
    float boot_reference[4];
    memcpy(boot_reference, imu.reference_q, sizeof boot_reference);
    assert(fabsf(saved_yaw) > 20.0f);
    imu_cal_protocol_init(&p, &imu, send_line, 0);
    t += 12000U;
    assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    assert(imu.attitude_valid);
    imu660rb_update_euler(&imu);
    saved_yaw = imu.yaw_deg;
    saved_continuous_yaw = imu.yaw_continuous_deg;
    t += 55000U;
    assert(imu660rb_poll(&imu, t, true) == IMU_ERR_SAMPLE_GAP);
    assert(!imu.attitude_valid && imu.attitude_losses == 1);
    bus_error = 1;
    t += 2500U;
    assert(imu660rb_poll(&imu, t, true) == IMU_ERR_IO);
    imu_cal_protocol_note_sample(&p, IMU_ERR_IO);
    bus_error = 0;
    imu_cal_protocol_update(&p, t);
    assert(strcmp(output, "IERR,1,0,1005,-8\n") == 0);
    output[0] = '\0';
    imu_cal_protocol_update(&p, t + 30000U);
    assert(!output[0]);

    gyro_z_counts = 120;
    accel_y_override = 0;
    accel_z_override = 4098;
    t += 55000U;
    assert(imu660rb_poll(&imu, t, true) == IMU_ERR_SAMPLE_GAP);
    for (uint32_t i = 0; i < 100U; ++i) {
        t += 2500U;
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
        assert(!imu.attitude_valid); /* No fresh stationary evidence. */
    }
    imu_cal_protocol_note_sample(&p, IMU_NEW_SAMPLE);
    command(&p, "ICAL,STATUS,1\n", t);
    assert(strstr(output, "IERR,1,1,1005,-8"));
    /* A stopped chassis with an out-of-range gravity magnitude can
     * smooth the gyro while holding attitude recovery. */
    accel_y_override = 0;
    accel_z_override = 4650;
    for (uint32_t i = 0; i < 100U; ++i) {
        t += 2500U;
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
        assert(!imu.attitude_valid);
    }
    assert(imu.gyro_telemetry_smoothed && imu.gravity_quiet_s == 0);
    accel_y_override = 0;
    accel_z_override = 4098;
    for (uint32_t i = 0; i < 100U; ++i) {
        t += 2500U;
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
        if (i < 75U) assert(!imu.attitude_valid);
    }
    assert(imu.attitude_valid && imu.attitude_losses == 1);
    assert(memcmp(imu.reference_q, boot_reference, sizeof boot_reference) == 0);
    assert(fabsf(imu.roll_deg) < 0.08f);
    assert(fabsf(imu.yaw_deg - saved_yaw) < 0.01f);
    assert(fabsf(imu.yaw_continuous_deg - saved_continuous_yaw) < 0.01f);
    command(&p, "ICAL,STATUS,2\n", t);
    assert(strstr(output, "IERR,1,2,0,0"));

    /* Feed known quaternions through the wire formatter at 100 Hz. */
    accel_y_override = accel_z_override = 0;
    assert(imu660rb_init(&imu, &port) == IMU_OK && imu.calibration_loaded);
    for (uint32_t i = 0; i < 100U; ++i) {
        t += 2500U;
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    assert(imu.attitude_valid && imu.gyro_telemetry_smoothed);
    float roll, pitch, yaw;
    float roll_min = 1.0f, roll_max = -1.0f;
    const float half_rad = 0.00872664626f;
    for (uint32_t i = 0; i < 300U; ++i) {
        const float direction = (i & 1U) ? -1.0f : 1.0f;
        const float yaw_half = direction * 179.97f * half_rad;
        const float roll_half = direction * 0.05f * half_rad;
        imu.q[0] = cosf(yaw_half) * cosf(roll_half);
        imu.q[1] = cosf(yaw_half) * sinf(roll_half);
        imu.q[2] = sinf(yaw_half) * sinf(roll_half);
        imu.q[3] = sinf(yaw_half) * cosf(roll_half);
        imu.sample_us += 10000U;
        assert(imu660rb_format_telemetry(&imu, i, frame, sizeof frame) > 0);
        assert(sscanf(frame, "IMU,%*u,%*u,%f,%f,%f", &roll, &pitch, &yaw) == 3);
        assert(fabsf(yaw) > 179.9f && fabsf(imu.roll_deg - direction * 0.05f) < 0.001f);
        if (i >= 220U) {
            roll_min = fminf(roll_min, roll);
            roll_max = fmaxf(roll_max, roll);
        }
    }
    assert(roll_max - roll_min < 0.003f);
    /* A slow tilt can outgrow the stationary filter, with at most 0.10 deg lag. */
    imu.q[0] = cosf(0.3f * half_rad);
    imu.q[1] = sinf(0.3f * half_rad);
    imu.q[2] = imu.q[3] = 0;
    imu.sample_us += 10000U;
    assert(imu660rb_format_telemetry(&imu, 300, frame, sizeof frame) > 0);
    assert(sscanf(frame, "IMU,%*u,%*u,%f,%f,%f", &roll, &pitch, &yaw) == 3);
    assert(fabsf(roll - 0.2f) < 0.001f);

    imu660rb_set_stationary_hint(&imu, imu.sample_us, false);
    assert(imu660rb_format_telemetry(&imu, 301, frame, sizeof frame) > 0);
    assert(sscanf(frame, "IMU,%*u,%*u,%f,%f,%f", &roll, &pitch, &yaw) == 3);
    assert(fabsf(roll - 0.3f) < 0.001f && !imu.attitude_telemetry_started);

    /* Repeated conversion of the same sample and quaternion uses the cache. */
    imu660rb_update_euler(&imu);
    imu.roll_deg = 123.0f;
    imu660rb_update_euler(&imu);
    assert(imu.roll_deg == 123.0f);
    imu.q[1] = 0;
    imu660rb_update_euler(&imu);
    assert(fabsf(imu.roll_deg) < 0.001f);

    /* A torn commit in the newer slot must fall back to the older record. */
    memset(slots, 255, sizeof slots);
    assert(imu660rb_init(&imu, &port) == IMU_OK);
    imu.calibrated = true;
    imu.cal.gyro_bias[0] = 1.0f;
    assert(imu660rb_save_calibration(&imu) == IMU_OK);
    imu.cal.gyro_bias[0] = 2.0f;
    assert(imu660rb_save_calibration(&imu) == IMU_OK);
    memset(&slots[1][88], 0xff, 8);
    assert(imu660rb_init(&reboot, &port) == IMU_OK);
    assert(reboot.calibrated && reboot.cal.gyro_bias[0] == 1.0f);
    memset(&slots[0][88], 0xff, 8);
    assert(imu660rb_init(&reboot, &port) == IMU_OK);
    assert(!reboot.calibrated && reboot.storage_status == IMU_ERR_NO_CALIBRATION);

    ImuCalProtocol reset_protocol;
    imu.calibration_state = IMU_CAL_IDLE;
    imu.ready = true;
    imu_cal_protocol_init(&reset_protocol, &imu, send_line, 0);
    imu.attitude_valid = true;
    imu.reference_started = true;
    imu.attitude_integral[0] = 0.01f;
    imu.attitude_integral[1] = -0.01f;
    imu.attitude_integral[2] = 0.01f;
    imu.yaw_deg = 12.0f;
    imu.yaw_continuous_deg = 12.0f;
    command(&reset_protocol, "ICAL,RESET_ATT,1\n", t);
    assert(strstr(output, "ICAL,ACK,1,RESET_ATT,ACCEPTED\n"));
    assert(!imu.attitude_valid && !imu.reference_started && imu.yaw_deg == 0.0f);
    assert(imu.attitude_integral[0] == 0.0f && imu.attitude_integral[1] == 0.0f &&
           imu.attitude_integral[2] == 0.0f);
    output[0] = '\0';
    reset_protocol.motor_running = true;
    command(&reset_protocol, "ICAL,RESET_ATT,2\n", t);
    assert(strstr(output, "ICAL,ACK,2,RESET_ATT,E2009\n"));
    assert(strstr(output, "IERR,1,2,2009,0\n"));
    output[0] = '\0';
    reset_protocol.motor_running = false;
    imu.calibration_state = IMU_CAL_SAMPLING;
    command(&reset_protocol, "ICAL,RESET_ATT,3\n", t);
    assert(strstr(output, "ICAL,ACK,3,RESET_ATT,E2001\n"));
    assert(strstr(output, "IERR,1,3,2001,0\n"));
    output[0] = '\0';
    imu.calibration_state = IMU_CAL_IDLE;
    imu.ready = false;
    command(&reset_protocol, "ICAL,RESET_ATT,4\n", t);
    assert(strstr(output, "ICAL,ACK,4,RESET_ATT,E1004\n"));

    imu.ready = true;
    output[0] = '\0';
    command(&reset_protocol, "ICAL,SET_ZSCALE,5,10500\n", t);
    assert(strstr(output, "ICAL,ACK,5,SET_ZSCALE,ACCEPTED\n"));
    output[0] = '\0';
    command(&reset_protocol, "ICAL,GET_ZSCALE,6\n", t);
    assert(strcmp(output, "ICAL,ZSCALE,6,10500\n") == 0);
    output[0] = '\0';
    command(&reset_protocol, "ICAL,SET_ZSCALE,7,4999\n", t);
    assert(strstr(output, "ICAL,ACK,7,SET_ZSCALE,E"));

    /* startup_zero 静止收敛写入 runtime_gyro_trim_dps 且同步反映到 gyro_dps */
    assert(imu660rb_init(&imu, &port) == IMU_OK);
    gyro_z_counts = 10; /* 0.35 dps */
    accel_y_override = 0;
    accel_z_override = 4098;
    for (uint32_t i = 0; i < 1100U; ++i) {
        t += 2500U;
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    assert(imu.startup_zero_done);
    assert(fabsf(imu.runtime_gyro_trim_dps[2] - 0.35f) < 0.05f);
    assert(fabsf(imu.gyro_dps[2]) < 0.05f);

    /* startup_zero 中途移动应中止并回退 Flash 零偏 */
    assert(imu660rb_init(&imu, &port) == IMU_OK);
    gyro_z_counts = 200; /* 7.0 dps (> 2.0 dps 静止门槛) */
    t += 2500U;
    assert(imu660rb_poll(&imu, t, false) == IMU_NEW_SAMPLE);
    assert(!imu.startup_zero_active && !imu.startup_zero_done);
    assert(imu.runtime_gyro_trim_dps[2] == 0.0f);

    /* 回归 1：上电前 20 帧 stationary_hint=false，随后连续静止 2.5 s 仍能完成 startup_zero */
    assert(imu660rb_init(&imu, &port) == IMU_OK);
    gyro_z_counts = 10; /* 0.35 dps */
    accel_y_override = 0;
    accel_z_override = 4098;
    for (uint32_t i = 0; i < 20U; ++i) {
        t += 2500U;
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
        assert(imu.startup_zero_active && imu.startup_zero_count == 0U);
    }
    for (uint32_t i = 0; i < 1100U; ++i) {
        t += 2500U;
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    assert(imu.startup_zero_done);
    assert(fabsf(imu.runtime_gyro_trim_dps[2] - 0.35f) < 0.05f);

    /* 回归 2：0.60 dps 残余温漂下 update_runtime_trim 收敛且静置 >2.5 s 后 trim_quiet_s 越过 2.5f */
    assert(imu660rb_init(&imu, &port) == IMU_OK);
    imu.calibrated = true;
    memset(imu.cal.gyro_bias, 0, sizeof imu.cal.gyro_bias);
    imu.cal.gyro_scale[2] = 1.0f;
    imu.startup_zero_active = false;
    imu.runtime_gyro_trim_dps[2] = 0.25f;
    gyro_z_counts = 17; /* 34 * 0.0175 = 0.595 dps (> 0.5 dps) */
    for (uint32_t i = 0; i < 2000U; ++i) {
        t += 2500U;
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    assert(imu.trim_quiet_s > 2.5f);
    assert(imu.runtime_gyro_trim_dps[2] > 0.45f && imu.runtime_gyro_trim_dps[2] <= 0.65f);

    /* 回归 3：硬件 24-bit TIMESTAMP 步进 96 ticks (2400 us) 时，软件 now_us 抖动 ±800 us 仍精确积分 */
    assert(imu660rb_init(&imu, &port) == IMU_OK);
    imu.calibrated = true;
    memset(imu.cal.gyro_bias, 0, sizeof imu.cal.gyro_bias);
    imu.cal.gyro_scale[2] = 1.0f;
    imu.startup_zero_active = false;
    imu.runtime_gyro_trim_dps[2] = 0.0f;
    upside_down = false;
    accel_y_override = 0;
    accel_z_override = 4098;
    gyro_z_counts = 0;
    simulate_hw_ts = true;
    hw_ts_ticks = 1000U;
    for (uint32_t i = 0; i < 100U; ++i) {
        t += 2400U;
        hw_ts_ticks += 96U;
        if (i % 4U == 0U) imu660rb_set_stationary_hint(&imu, t, true);
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    assert(imu.attitude_valid);
    imu660rb_update_euler(&imu);
    const float yaw_before = imu.yaw_continuous_deg;
    gyro_z_counts = 1000; /* +35.0 dps */
    for (uint32_t i = 0; i < 200U; ++i) {
        const int32_t jitter = (i & 1U) ? 800 : -800;
        const uint32_t t_step = (uint32_t)(2400 + jitter);
        t += t_step;
        hw_ts_ticks += 96U; /* 精确 2400 us */
        assert(imu660rb_poll(&imu, t, true) == IMU_NEW_SAMPLE);
    }
    imu660rb_update_euler(&imu);
    const float expected_dyaw = 35.0f * (200.0f * 0.0024f); /* 16.8 deg */
    assert(fabsf((imu.yaw_continuous_deg - yaw_before) - expected_dyaw) < 0.6f);
    simulate_hw_ts = false;

    puts("calibration tests passed: real driver, commands, error codes, deduplication, calibration, persistence/reload, motion, cancellation, save failure, timeout, attitude reset");
    return 0;
}

#endif
