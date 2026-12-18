#include "imu660rb_calibration_protocol.h"
#include <stdio.h>
#include <string.h>

ImuErrorCode imu_cal_error_from_result(int r) {
    switch (r) {
    case IMU_OK: case IMU_NEW_SAMPLE: return IMU_E_OK;
    case IMU_ERR_IO: return IMU_E_IO;
    case IMU_ERR_ID: return IMU_E_ID;
    case IMU_ERR_RESET: return IMU_E_RESET;
    case IMU_ERR_STORAGE: return IMU_E_STORAGE;
    case IMU_ERR_NO_CALIBRATION: return IMU_E_NO_CALIBRATION;
    case IMU_ERR_STORAGE_UNKNOWN: return IMU_E_STORAGE_UNKNOWN;
    case IMU_ERR_BUSY: return IMU_E_BUSY;
    case IMU_ERR_SAMPLE_GAP: return IMU_E_SAMPLE_GAP;
    case IMU_ERR_RANGE: return IMU_E_RANGE;
    case IMU_ERR_ATTITUDE: return IMU_E_ATTITUDE;
    default: return IMU_E_ARGUMENT;
    }
}
void imu_cal_protocol_set_init_result(ImuCalProtocol *p, int r) { if (p) p->init_result = r; }
void imu_cal_protocol_note_sample(ImuCalProtocol *p, int r) {
    if (p && r != IMU_OK) p->sample_result = r;
}
static ImuErrorCode current_error(ImuCalProtocol *p, int *detail) {
    *detail = 0;
    if (p->init_result < 0) { *detail = p->init_result; return imu_cal_error_from_result(*detail); }
    if (!p->imu->ready) return IMU_E_NOT_READY;
    switch (p->imu->calibration_state) {
    case IMU_CAL_MOTION:
        *detail = (int)p->imu->calibration_motion_detail;
        return IMU_E_MOTION;
    case IMU_CAL_TIMEOUT: return IMU_E_TIMEOUT;
    case IMU_CAL_CANCELLED: return IMU_E_CANCELLED;
    case IMU_CAL_SAVE_FAILED: *detail=p->imu->storage_status; return IMU_E_SAVE_FAILED;
    default: break;
    }
    if (p->imu->tilt_started && !p->imu->attitude_valid && p->imu->attitude_loss_reason < 0) {
        *detail = p->imu->attitude_loss_reason;
        return imu_cal_error_from_result(*detail);
    }
    if (p->sample_result < 0) { *detail=p->sample_result; return imu_cal_error_from_result(*detail); }
    *detail=p->imu->storage_status;
    return imu_cal_error_from_result(*detail);
}
static void diagnostic(char *out, size_t size, uint32_t id, ImuErrorCode code, int detail) {
    size_t n = strlen(out);
    if (n < size) (void)snprintf(out+n, size-n, "IERR,1,%lu,%u,%d\n",
        (unsigned long)id, (unsigned)code, detail);
}
static const char *state(ImuCalibrationState s) {
    switch (s) {
    case IMU_CAL_IDLE: return "IDLE";
    case IMU_CAL_SAMPLING: return "SAMPLING";
    case IMU_CAL_SAVED: return "SAVED";
    case IMU_CAL_MOTION: return "MOTION";
    case IMU_CAL_TIMEOUT: return "TIMEOUT";
    case IMU_CAL_SAVE_FAILED: return "SAVE_FAILED";
    case IMU_CAL_CANCELLED: return "CANCELLED";
    default: return "UNKNOWN";
    }
}
static int emit(ImuCalProtocol *p, const char *s) {
    return p->send(p->context, s, strlen(s)) == 0 ? 0 : 1;
}
static bool number(const char *s, uint32_t *v) {
    uint32_t n = 0;
    if (!*s) return false;
    while (*s) {
        unsigned d;
        if (*s < '0' || *s > '9') return false;
        d = (unsigned)(*s++ - '0');
        if (n > (UINT32_MAX - d) / 10U) return false;
        n = n * 10U + d;
    }
    *v = n;
    return true;
}
static void status(ImuCalProtocol *p, char *out, size_t size, const char *kind,
                   uint32_t id, uint32_t now) {
    Imu660rb *s = p->imu;
    uint32_t target = (s->calibration_duration_us / 1000U * IMU660RB_SAMPLE_HZ + 999U) / 1000U;
    uint32_t elapsed = p->active ? (uint32_t)(now - s->calibration_started_us) / 1000U : 0U;
    (void)snprintf(out, size, "ICAL,%s,%lu,%s,%u,%u,%d,%lu,%lu,%lu,%lu\n", kind,
        (unsigned long)id, state(s->calibration_state), (unsigned)s->calibrated,
        (unsigned)s->calibration_loaded, s->storage_status,
        (unsigned long)s->calibration_samples, (unsigned long)target,
        (unsigned long)elapsed, (unsigned long)(p->active ? p->active_id : 0U));
    int detail;
    ImuErrorCode code = current_error(p, &detail);
    diagnostic(out, size, id, code, detail);
}
void imu_cal_protocol_init(ImuCalProtocol *p, Imu660rb *imu, ImuCalSend send, void *context) {
    if (!p) return;
    memset(p, 0, sizeof *p);
    p->imu = imu; p->send = send; p->context = context;
    p->init_result = (imu && imu->ready) ? IMU_OK : IMU_ERR_ARGUMENT;
}
int imu_cal_protocol_command(ImuCalProtocol *p, const char *line, size_t length,
                             uint32_t now) {
    char copy[96], *fields[4], *q;
    unsigned count = 0;
    uint32_t id, duration = 0;
    int result;
    if (!p || !p->imu || !p->send || !line || length == 0 || length >= sizeof copy) return -2;
    if (line[length - 1] == '\r') --length;
    if (!length || memchr(line, '\0', length) || memchr(line, '\n', length)) return -2;
    memcpy(copy, line, length); copy[length] = '\0';
    if (p->have_id && strcmp(copy, p->last_command) == 0) return emit(p, p->last_reply);
    q = copy;
    fields[count++] = q;
    while (*q) {
        if (*q == ',') { *q = '\0'; if (count == 4) return -2; fields[count++] = q + 1; }
        ++q;
    }
    if (count < 3 || strcmp(fields[0], "ICAL") || !number(fields[2], &id) || id == 0) return -2;
    if (p->have_id && id <= p->last_id) {
        char reply[80];
        (void)snprintf(reply, sizeof reply, "ICAL,ERR,%lu,E2003\n", (unsigned long)id);
        return emit(p, reply);
    }
    memcpy(p->last_command, line, length); p->last_command[length] = '\0';
    p->last_id = id; p->have_id = true;
    if (!strcmp(fields[1], "STATUS") && count == 3) {
        status(p, p->last_reply, sizeof p->last_reply, "STATUS", id, now);
    } else if (!strcmp(fields[1], "RESET_ATT") && count == 3) {
        ImuErrorCode code = IMU_E_OK;
        int detail = 0;
        if (p->motor_running) code = IMU_E_MOTOR_RUNNING;
        else if (p->active || p->imu->calibration_state == IMU_CAL_SAMPLING)
            code = IMU_E_BUSY;
        else if (!p->imu->ready) {
            detail = p->init_result;
            code = IMU_E_NOT_READY;
        } else {
            imu660rb_reset_attitude(p->imu);
        }
        if (code == IMU_E_OK)
            (void)snprintf(p->last_reply, sizeof p->last_reply,
                           "ICAL,ACK,%lu,RESET_ATT,ACCEPTED\n", (unsigned long)id);
        else {
            (void)snprintf(p->last_reply, sizeof p->last_reply,
                           "ICAL,ACK,%lu,RESET_ATT,E%u\n", (unsigned long)id,
                           (unsigned)code);
            diagnostic(p->last_reply, sizeof p->last_reply, id, code, detail);
        }
    } else if (!strcmp(fields[1], "START") && (count == 3 || count == 4) &&
               (count == 3 || number(fields[3], &duration))) {
        ImuErrorCode code = IMU_E_OK;
        int detail = 0;
        if (p->motor_running) code = IMU_E_MOTOR_RUNNING;
        else if (p->active || p->imu->calibration_state == IMU_CAL_SAMPLING) code = IMU_E_BUSY;
        else if (!p->imu->ready) {
            detail = p->init_result;
            code = detail < 0 ? imu_cal_error_from_result(detail) : IMU_E_NOT_READY;
        } else if (duration != 0 && duration != IMU660RB_CAL_DEFAULT_MS) code = IMU_E_DURATION;
        else {
            result = imu660rb_start_calibration(p->imu, now, duration);
            if (result == IMU_OK) { p->active = true; p->active_id = id; p->last_progress_us = now; }
            else { detail = result; code = imu_cal_error_from_result(result); }
        }
        if (code == IMU_E_OK)
            (void)snprintf(p->last_reply, sizeof p->last_reply, "ICAL,ACK,%lu,START,ACCEPTED\n", (unsigned long)id);
        else {
            (void)snprintf(p->last_reply, sizeof p->last_reply, "ICAL,ACK,%lu,START,E%u\n", (unsigned long)id, (unsigned)code);
            diagnostic(p->last_reply, sizeof p->last_reply, id, code, detail);
        }
    } else if (!strcmp(fields[1], "CANCEL") && count == 4 && number(fields[3], &duration)) {
        const char *reason = "E2007";
        if (p->active && duration == p->active_id && p->imu->calibration_state == IMU_CAL_SAMPLING) {
            imu660rb_cancel_calibration(p->imu); reason = "ACCEPTED";
        }
        (void)snprintf(p->last_reply, sizeof p->last_reply, "ICAL,ACK,%lu,CANCEL,%s\n", (unsigned long)id, reason);
    } else if (!strcmp(fields[1], "SET_ZSCALE") && count == 4 && number(fields[3], &duration)) {
        ImuErrorCode code = IMU_E_OK;
        int detail = 0;
        if (p->motor_running) code = IMU_E_MOTOR_RUNNING;
        else if (p->active || p->imu->calibration_state == IMU_CAL_SAMPLING) code = IMU_E_BUSY;
        else if (!p->imu->ready) {
            detail = p->init_result;
            code = IMU_E_NOT_READY;
        } else if (duration < 5000U || duration > 20000U) {
            code = IMU_E_DURATION;
        } else {
            p->imu->cal.gyro_scale[2] = (float)duration * 0.0001f;
            result = imu660rb_save_calibration(p->imu);
            if (result != IMU_OK) {
                detail = result;
                code = imu_cal_error_from_result(result);
            }
        }
        if (code == IMU_E_OK)
            (void)snprintf(p->last_reply, sizeof p->last_reply, "ICAL,ACK,%lu,SET_ZSCALE,ACCEPTED\n", (unsigned long)id);
        else {
            (void)snprintf(p->last_reply, sizeof p->last_reply, "ICAL,ACK,%lu,SET_ZSCALE,E%u\n", (unsigned long)id, (unsigned)code);
            diagnostic(p->last_reply, sizeof p->last_reply, id, code, detail);
        }
    } else if (!strcmp(fields[1], "GET_ZSCALE") && count == 3) {
        unsigned long scale_e4 = (unsigned long)(p->imu->cal.gyro_scale[2] * 10000.0f + 0.5f);
        (void)snprintf(p->last_reply, sizeof p->last_reply, "ICAL,ZSCALE,%lu,%lu\n", (unsigned long)id, scale_e4);
    } else {
        (void)snprintf(p->last_reply, sizeof p->last_reply, "ICAL,ERR,%lu,E2004\n", (unsigned long)id);
    }
    return emit(p, p->last_reply);
}
void imu_cal_protocol_update(ImuCalProtocol *p, uint32_t now) {
    char line[256];
    if (!p || !p->imu || !p->send) return;
    if (p->imu->attitude_losses != p->reported_attitude_losses &&
        (uint32_t)(now - p->last_loss_attempt_us) >= 25000U) {
        p->last_loss_attempt_us = now;
        const int reason = p->imu->attitude_loss_reason;
        line[0] = '\0';
        diagnostic(line, sizeof line, 0, imu_cal_error_from_result(reason), reason);
        if (emit(p, line) == 0) p->reported_attitude_losses = p->imu->attitude_losses;
    }
    if (!p->active) return;
    if (p->imu->calibration_state != IMU_CAL_SAMPLING) {
        status(p, line, sizeof line, "RESULT", p->active_id, now);
        if (emit(p, line) == 0) p->active = false;
    } else if ((uint32_t)(now - p->last_progress_us) >= 250000U) {
        status(p, line, sizeof line, "PROGRESS", p->active_id, now);
        if (emit(p, line) == 0) p->last_progress_us = now;
    }
}

void imu_cal_protocol_receive(ImuCalProtocol *p, const uint8_t *data, size_t length, uint32_t now) {
    if (!p || !data) return;
    for (size_t i = 0; i < length; ++i) {
        if (data[i] == '\n') {
            if (p->rx_overflow) {
                if (p->send) (void)emit(p, "ICAL,ERR,0,E2006\n");
            } else {
                if (p->rx_length && p->rx[p->rx_length - 1U] == '\r') --p->rx_length;
                if (p->rx_length && imu_cal_protocol_command(p, p->rx, p->rx_length, now) == -2) {
                    if (p->send) (void)emit(p, "ICAL,ERR,0,E2005\n");
                }
            }
            p->rx_length = 0; p->rx_overflow = false;
        } else if (!p->rx_overflow) {
            if (p->rx_length < sizeof p->rx - 1U) p->rx[p->rx_length++] = (char)data[i];
            else p->rx_overflow = true;
        }
    }
}
