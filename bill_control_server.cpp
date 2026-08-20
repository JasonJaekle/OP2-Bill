/*
 * bill_control_server.cpp
 * TCP control server for ROBOTIS-OP2 "Bill"
 * Accepts text commands over TCP port 5555
 * Camera streams on port 8080 (MJPEG)
 *
 * Build on Bill:
 *   cd ~/bill_control && make
 *
 * Run:
 *   sudo ./bill_control
 *
 * Commands (newline-terminated):
 *   PING              - connectivity test
 *   STATUS            - walking/action state
 *   ACTION <page>     - play motion page (1-255)
 *   WALK <x> <y> <a>  - set walk speed (forward, lateral, turn)
 *   WALK_STOP         - stop walking
 *   STAND             - play stand-up page
 *   SIT               - play sit-down page
 *   HEAD <pan> <tilt> - move head (degrees)
 *   FOCUS <delta>      - adjust camera manual focus by delta (clamped 0-1023;
 *                        disables autofocus on first use)
 *   FOCUS_AUTO         - re-enable camera autofocus
 *   ZOOM <delta>       - adjust camera digital zoom by delta (clamped 0-3)
 *   LOG_START          - start walking data logger (10Hz CSV)
 *   LOG_STOP           - stop logger, returns file path
 *   LOG_PARAMS         - dump current walking parameters
 *   SERVO_CHECK        - read torque/position/load from all servos
 *   TORQUE_ON          - force-enable torque on all servos
 *   MIC_CHECK          - read raw CM-740 mic ADC registers (left/right,
 *                        0-1023 waveform samples) - diagnostic only
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <pthread.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <libgen.h>
#include <sys/time.h>
#include <sys/stat.h>
#include <time.h>
#include <fcntl.h>
#include <sys/ioctl.h>

#include "mjpg_streamer.h"
#include "LinuxDARwIn.h"

using namespace Robot;

#define CONTROL_PORT 5555
#define MOTION_FILE_PATH "/robotis/Data/motion_4096.bin"
#define INI_FILE_PATH    "/robotis/Data/config.ini"
#define U2D_DEV_NAME0   "/dev/ttyUSB0"
#define U2D_DEV_NAME1   "/dev/ttyUSB1"

// Globals
LinuxCM730 linux_cm730(U2D_DEV_NAME0);
CM730 cm730(&linux_cm730);
bool g_running = true;

void send_response(int client_fd, const char *msg) {
    send(client_fd, msg, strlen(msg), 0);
}

// ===================== Camera Focus/Zoom Control =====================
// Opening a second fd on the camera device purely for VIDIOC_G_CTRL /
// VIDIOC_S_CTRL does not interfere with cam_stream.py's separate streaming
// fd - V4L2 controls are device-wide, not per-fd.
#include <linux/videodev2.h>

#define CAMERA_DEV_PATH "/dev/video0"
#define CAMERA_FOCUS_MIN 0
#define CAMERA_FOCUS_MAX 1023
#define CAMERA_ZOOM_MIN 0
#define CAMERA_ZOOM_MAX 3

int g_camera_fd = -1;
int g_focus_value = 0;
int g_zoom_value = 0;
bool g_focus_auto_disabled = false;

bool camera_get_ctrl(unsigned int id, int *out_value) {
    struct v4l2_control ctrl;
    ctrl.id = id;
    ctrl.value = 0;
    if (ioctl(g_camera_fd, VIDIOC_G_CTRL, &ctrl) != 0) return false;
    *out_value = ctrl.value;
    return true;
}

bool camera_set_ctrl(unsigned int id, int value) {
    struct v4l2_control ctrl;
    ctrl.id = id;
    ctrl.value = value;
    return ioctl(g_camera_fd, VIDIOC_S_CTRL, &ctrl) == 0;
}

void init_camera_controls() {
    g_camera_fd = open(CAMERA_DEV_PATH, O_RDWR);
    if (g_camera_fd < 0) {
        printf("[WARN] Cannot open %s for focus/zoom control (FOCUS/ZOOM commands will be unavailable)\n", CAMERA_DEV_PATH);
        return;
    }
    int val = 0;
    if (camera_get_ctrl(V4L2_CID_FOCUS_ABSOLUTE, &val)) g_focus_value = val;
    if (camera_get_ctrl(V4L2_CID_ZOOM_ABSOLUTE, &val)) g_zoom_value = val;
    printf("[OK] Camera focus/zoom control ready (focus=%d zoom=%d)\n", g_focus_value, g_zoom_value);
}

// ===================== Walking Data Logger =====================
static FILE *g_log_file = NULL;
static volatile bool g_logging = false;
static pthread_t g_log_thread;
static char g_log_path[256] = {0};

static long long log_get_ms() {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (long long)tv.tv_sec * 1000LL + tv.tv_usec / 1000;
}

// Short joint names for CSV header
static const char* JOINT_SHORT[] = {
    "",
    "R_SH_P", "L_SH_P", "R_SH_R", "L_SH_R", "R_ELB", "L_ELB",
    "R_HIP_Y", "L_HIP_Y", "R_HIP_R", "L_HIP_R", "R_HIP_P", "L_HIP_P",
    "R_KNEE", "L_KNEE", "R_ANK_P", "L_ANK_P", "R_ANK_R", "L_ANK_R",
    "HEAD_P", "HEAD_T"
};

static void log_write_header() {
    Walking *w = Walking::GetInstance();

    // Walking parameters as comment block
    fprintf(g_log_file, "# Bill Walking Data Log\n");
    fprintf(g_log_file, "# Collected at 10Hz (100ms intervals)\n");
    fprintf(g_log_file, "# Walking Parameters (at log start):\n");
    fprintf(g_log_file, "#   PERIOD_TIME=%.1f  DSP_RATIO=%.2f  STEP_FB_RATIO=%.2f\n",
            w->PERIOD_TIME, w->DSP_RATIO, w->STEP_FB_RATIO);
    fprintf(g_log_file, "#   X_OFFSET=%.1f  Y_OFFSET=%.1f  Z_OFFSET=%.1f\n",
            w->X_OFFSET, w->Y_OFFSET, w->Z_OFFSET);
    fprintf(g_log_file, "#   A_OFFSET=%.1f  P_OFFSET=%.1f  R_OFFSET=%.1f\n",
            w->A_OFFSET, w->P_OFFSET, w->R_OFFSET);
    fprintf(g_log_file, "#   Z_MOVE_AMPLITUDE=%.1f\n", w->Z_MOVE_AMPLITUDE);
    fprintf(g_log_file, "#   Y_SWAP_AMPLITUDE=%.1f  Z_SWAP_AMPLITUDE=%.1f\n",
            w->Y_SWAP_AMPLITUDE, w->Z_SWAP_AMPLITUDE);
    fprintf(g_log_file, "#   HIP_PITCH_OFFSET=%.1f  PELVIS_OFFSET=%.1f\n",
            w->HIP_PITCH_OFFSET, w->PELVIS_OFFSET);
    fprintf(g_log_file, "#   ARM_SWING_GAIN=%.2f\n", w->ARM_SWING_GAIN);
    fprintf(g_log_file, "#   BALANCE_ENABLE=%d\n", w->BALANCE_ENABLE ? 1 : 0);
    fprintf(g_log_file, "#   BALANCE_KNEE=%.2f  ANKLE_PITCH=%.2f  HIP_ROLL=%.2f  ANKLE_ROLL=%.2f\n",
            w->BALANCE_KNEE_GAIN, w->BALANCE_ANKLE_PITCH_GAIN,
            w->BALANCE_HIP_ROLL_GAIN, w->BALANCE_ANKLE_ROLL_GAIN);
    fprintf(g_log_file, "#   P_GAIN=%d  I_GAIN=%d  D_GAIN=%d\n",
            w->P_GAIN, w->I_GAIN, w->D_GAIN);

    // CSV column header
    fprintf(g_log_file, "time_ms,walking,phase,x_amp,y_amp,a_amp,"
                        "gyro_fb,gyro_rl,accel_fb,accel_rl,swing_y,swing_z");
    for (int id = 1; id < JointData::NUMBER_OF_JOINTS; id++) {
        fprintf(g_log_file, ",%s_goal,%s_pos,%s_speed,%s_load",
                JOINT_SHORT[id], JOINT_SHORT[id], JOINT_SHORT[id], JOINT_SHORT[id]);
    }
    fprintf(g_log_file, ",voltage\n");
    fflush(g_log_file);
}

static void *log_thread_func(void *) {
    long long start_ms = log_get_ms();
    printf("[LOG] Logger thread running (10Hz)\n");

    while (g_logging && g_running) {
        long long sample_start = log_get_ms();
        long long ts = sample_start - start_ms;

        Walking *w = Walking::GetInstance();
        int walking = w->IsRunning() ? 1 : 0;
        int phase = w->GetCurrentPhase();

        // Current walk command amplitudes
        double x_amp = w->X_MOVE_AMPLITUDE;
        double y_amp = w->Y_MOVE_AMPLITUDE;
        double a_amp = w->A_MOVE_AMPLITUDE;

        // IMU from MotionStatus (updated at 125Hz, no bus read)
        int gyro_fb = MotionStatus::FB_GYRO;
        int gyro_rl = MotionStatus::RL_GYRO;
        int accel_fb = MotionStatus::FB_ACCEL;
        int accel_rl = MotionStatus::RL_ACCEL;
        double swing_y = w->GetBodySwingY();
        double swing_z = w->GetBodySwingZ();

        fprintf(g_log_file, "%lld,%d,%d,%.1f,%.1f,%.1f,%d,%d,%d,%d,%.2f,%.2f",
                ts, walking, phase, x_amp, y_amp, a_amp,
                gyro_fb, gyro_rl, accel_fb, accel_rl, swing_y, swing_z);

        // Per-servo: goal from MotionStatus, present data from bus via ReadTable
        int voltage = 0;
        for (int id = 1; id < JointData::NUMBER_OF_JOINTS; id++) {
            int goal = MotionStatus::m_CurrentJoints.GetValue(id);
            unsigned char table[MX28::MAXNUM_ADDRESS] = {0};
            int error = 0;

            int result = cm730.ReadTable(id, MX28::P_PRESENT_POSITION_L,
                                         MX28::P_PRESENT_TEMPERATURE, table, &error);
            if (result == CM730::SUCCESS) {
                int pos   = CM730::MakeWord(table[MX28::P_PRESENT_POSITION_L],
                                            table[MX28::P_PRESENT_POSITION_H]);
                int speed = CM730::MakeWord(table[MX28::P_PRESENT_SPEED_L],
                                            table[MX28::P_PRESENT_SPEED_H]);
                int load  = CM730::MakeWord(table[MX28::P_PRESENT_LOAD_L],
                                            table[MX28::P_PRESENT_LOAD_H]);
                if (id == 1) voltage = table[MX28::P_PRESENT_VOLTAGE];

                fprintf(g_log_file, ",%d,%d,%d,%d", goal, pos, speed, load);
            } else {
                fprintf(g_log_file, ",%d,-1,-1,-1", goal);
            }

            usleep(500); // 0.5ms gap between reads to yield to motion timer
        }

        fprintf(g_log_file, ",%d\n", voltage);
        fflush(g_log_file);

        // Sleep to maintain ~10Hz rate
        long long elapsed = log_get_ms() - sample_start;
        if (elapsed < 100) usleep((100 - elapsed) * 1000);
    }

    printf("[LOG] Logger thread stopped\n");
    return NULL;
}

static void log_start(int client_fd) {
    if (g_logging) {
        char msg[300];
        snprintf(msg, sizeof(msg), "ERR: already logging to %s\n", g_log_path);
        send(client_fd, msg, strlen(msg), 0);
        return;
    }

    // Create logs directory
    mkdir("/home/robotis/bill_control/logs", 0755);

    // Generate timestamped filename
    time_t now = time(NULL);
    struct tm *t = localtime(&now);
    snprintf(g_log_path, sizeof(g_log_path),
             "/home/robotis/bill_control/logs/walk_%04d%02d%02d_%02d%02d%02d.csv",
             t->tm_year + 1900, t->tm_mon + 1, t->tm_mday,
             t->tm_hour, t->tm_min, t->tm_sec);

    g_log_file = fopen(g_log_path, "w");
    if (!g_log_file) {
        char msg[300];
        snprintf(msg, sizeof(msg), "ERR: cannot create %s\n", g_log_path);
        send(client_fd, msg, strlen(msg), 0);
        return;
    }

    log_write_header();
    g_logging = true;
    pthread_create(&g_log_thread, NULL, log_thread_func, NULL);

    char msg[300];
    snprintf(msg, sizeof(msg), "OK: logging to %s\n", g_log_path);
    send(client_fd, msg, strlen(msg), 0);
}

static void log_stop(int client_fd) {
    if (!g_logging) {
        send_response(client_fd, "ERR: not logging\n");
        return;
    }

    g_logging = false;
    pthread_join(g_log_thread, NULL);
    fclose(g_log_file);
    g_log_file = NULL;

    char msg[300];
    snprintf(msg, sizeof(msg), "OK: log saved to %s\n", g_log_path);
    send(client_fd, msg, strlen(msg), 0);
}
// =================== End Walking Data Logger ===================

void sighandler(int sig) {
    g_running = false;
}

void handle_command(int client_fd, char *cmd) {
    char response[256];

    // Trim newline/carriage return
    char *p = strchr(cmd, '\n'); if (p) *p = 0;
    p = strchr(cmd, '\r'); if (p) *p = 0;

    // Skip empty lines
    if (strlen(cmd) == 0) return;

    printf("CMD: %s\n", cmd);

    if (strncmp(cmd, "ACTION ", 7) == 0) {
        int page = atoi(cmd + 7);
        if (page < 1 || page > 255) {
            send_response(client_fd, "ERR: page must be 1-255\n");
            return;
        }
        // Stop walking first
        Walking::GetInstance()->Stop();
        while (Walking::GetInstance()->IsRunning()) usleep(8000);

        // Enable body for action
        Action::GetInstance()->m_Joint.SetEnableBody(true, true);
        MotionManager::GetInstance()->SetEnable(true);

        if (Action::GetInstance()->Start(page) == false) {
            snprintf(response, sizeof(response), "ERR: failed to start page %d\n", page);
            send_response(client_fd, response);
            return;
        }
        while (Action::GetInstance()->IsRunning()) usleep(8000);
        snprintf(response, sizeof(response), "OK: action %d done\n", page);
        send_response(client_fd, response);

    } else if (strncmp(cmd, "WALK ", 5) == 0) {
        double x = 0, y = 0, a = 0;
        sscanf(cmd + 5, "%lf %lf %lf", &x, &y, &a);

        // Ensure walking module has control
        Walking::GetInstance()->m_Joint.SetEnableBodyWithoutHead(true, true);
        MotionManager::GetInstance()->SetEnable(true);

        Walking::GetInstance()->X_MOVE_AMPLITUDE = x;
        Walking::GetInstance()->Y_MOVE_AMPLITUDE = y;
        Walking::GetInstance()->A_MOVE_AMPLITUDE = a;

        if (!Walking::GetInstance()->IsRunning())
            Walking::GetInstance()->Start();

        snprintf(response, sizeof(response), "OK: walk x=%.1f y=%.1f a=%.1f\n", x, y, a);
        send_response(client_fd, response);

    } else if (strcmp(cmd, "WALK_STOP") == 0) {
        Walking::GetInstance()->Stop();
        while (Walking::GetInstance()->IsRunning()) usleep(8000);
        send_response(client_fd, "OK: walk stopped\n");

    } else if (strncmp(cmd, "HEAD ", 5) == 0) {
        double pan = 0, tilt = 0;
        sscanf(cmd + 5, "%lf %lf", &pan, &tilt);
        // Give Head module control of head joints
        Head::GetInstance()->m_Joint.SetEnableHeadOnly(true, true);
        MotionManager::GetInstance()->SetEnable(true);
        Head::GetInstance()->MoveByAngle(pan, tilt);
        snprintf(response, sizeof(response), "OK: head pan=%.1f tilt=%.1f\n", pan, tilt);
        send_response(client_fd, response);

    } else if (strncmp(cmd, "FOCUS ", 6) == 0) {
        if (g_camera_fd < 0) {
            send_response(client_fd, "ERR: camera control not available\n");
            return;
        }
        int delta = atoi(cmd + 6);
        if (!g_focus_auto_disabled) {
            // Capture wherever autofocus actually left the lens right before
            // switching to manual, so the first manual step nudges from the
            // real current position instead of a stale startup snapshot.
            int current = g_focus_value;
            if (camera_get_ctrl(V4L2_CID_FOCUS_ABSOLUTE, &current)) g_focus_value = current;
            camera_set_ctrl(V4L2_CID_FOCUS_AUTO, 0);
            g_focus_auto_disabled = true;
        }
        g_focus_value += delta;
        if (g_focus_value < CAMERA_FOCUS_MIN) g_focus_value = CAMERA_FOCUS_MIN;
        if (g_focus_value > CAMERA_FOCUS_MAX) g_focus_value = CAMERA_FOCUS_MAX;
        if (!camera_set_ctrl(V4L2_CID_FOCUS_ABSOLUTE, g_focus_value)) {
            send_response(client_fd, "ERR: failed to set focus\n");
            return;
        }
        snprintf(response, sizeof(response), "OK: focus=%d\n", g_focus_value);
        send_response(client_fd, response);

    } else if (strcmp(cmd, "FOCUS_AUTO") == 0) {
        if (g_camera_fd < 0) {
            send_response(client_fd, "ERR: camera control not available\n");
            return;
        }
        if (!camera_set_ctrl(V4L2_CID_FOCUS_AUTO, 1)) {
            send_response(client_fd, "ERR: failed to enable autofocus\n");
            return;
        }
        g_focus_auto_disabled = false;
        send_response(client_fd, "OK: focus=auto\n");

    } else if (strncmp(cmd, "ZOOM ", 5) == 0) {
        if (g_camera_fd < 0) {
            send_response(client_fd, "ERR: camera control not available\n");
            return;
        }
        int delta = atoi(cmd + 5);
        g_zoom_value += delta;
        if (g_zoom_value < CAMERA_ZOOM_MIN) g_zoom_value = CAMERA_ZOOM_MIN;
        if (g_zoom_value > CAMERA_ZOOM_MAX) g_zoom_value = CAMERA_ZOOM_MAX;
        if (!camera_set_ctrl(V4L2_CID_ZOOM_ABSOLUTE, g_zoom_value)) {
            send_response(client_fd, "ERR: failed to set zoom\n");
            return;
        }
        snprintf(response, sizeof(response), "OK: zoom=%d\n", g_zoom_value);
        send_response(client_fd, response);

    } else if (strcmp(cmd, "STAND") == 0) {
        Walking::GetInstance()->Stop();
        while (Walking::GetInstance()->IsRunning()) usleep(8000);
        Action::GetInstance()->m_Joint.SetEnableBody(true, true);
        MotionManager::GetInstance()->SetEnable(true);
        Action::GetInstance()->Start(1);
        while (Action::GetInstance()->IsRunning()) usleep(8000);
        send_response(client_fd, "OK: standing\n");

    } else if (strcmp(cmd, "SIT") == 0) {
        Walking::GetInstance()->Stop();
        while (Walking::GetInstance()->IsRunning()) usleep(8000);
        Action::GetInstance()->m_Joint.SetEnableBody(true, true);
        MotionManager::GetInstance()->SetEnable(true);
        Action::GetInstance()->Start(15);
        while (Action::GetInstance()->IsRunning()) usleep(8000);
        send_response(client_fd, "OK: sitting\n");

    } else if (strcmp(cmd, "STATUS") == 0) {
        snprintf(response, sizeof(response),
            "OK: walking=%d action=%d\n",
            Walking::GetInstance()->IsRunning() ? 1 : 0,
            Action::GetInstance()->IsRunning() ? 1 : 0);
        send_response(client_fd, response);

    } else if (strcmp(cmd, "PING") == 0) {
        send_response(client_fd, "OK: pong\n");

    } else if (strcmp(cmd, "BATTERY") == 0) {
        int value = 0;
        int error = 0;
        if (cm730.ReadByte(CM730::ID_CM, CM730::P_VOLTAGE, &value, &error) == CM730::SUCCESS) {
            double voltage = value * 0.1;
            // ROBOTIS LB-012: 3S LiPo 11.1V 1800mAh
            // Full: 12.6V, Nominal: 11.1V, Low: 9.9V, Cutoff: 9.0V
            // Currently powered by 12V supply (reads ~12.0V steady)
            int percent = (int)((voltage - 9.6) / (12.6 - 9.6) * 100.0);
            if (percent > 100) percent = 100;
            if (percent < 0) percent = 0;
            snprintf(response, sizeof(response), "OK: voltage=%.1f percent=%d\n", voltage, percent);
        } else {
            snprintf(response, sizeof(response), "ERR: cannot read voltage\n");
        }
        send_response(client_fd, response);

    } else if (strcmp(cmd, "MIC_CHECK") == 0) {
        // Temporary diagnostic: read raw CM-740 mic ADC registers to
        // confirm whether the hardware mics respond to sound. Not part of
        // the permanent command set.
        int mic_l = 0, mic_r = 0, error = 0;
        bool ok_l = cm730.ReadWord(CM730::ID_CM, CM730::P_LEFT_MIC_L, &mic_l, &error) == CM730::SUCCESS;
        bool ok_r = cm730.ReadWord(CM730::ID_CM, CM730::P_RIGHT_MIC_L, &mic_r, &error) == CM730::SUCCESS;
        if (ok_l || ok_r) {
            snprintf(response, sizeof(response), "OK: mic_left=%d mic_right=%d\n", mic_l, mic_r);
        } else {
            snprintf(response, sizeof(response), "ERR: cannot read mic registers\n");
        }
        send_response(client_fd, response);

    } else if (strncmp(cmd, "SAY ", 4) == 0) {
        char filepath[512];
        const char *filename = cmd + 4;
        // Sanitize: reject path traversal
        if (strchr(filename, '/') || strchr(filename, '\\') || strstr(filename, "..")) {
            send_response(client_fd, "ERR: invalid filename\n");
            return;
        }
        snprintf(filepath, sizeof(filepath),
            "mpg321 -q \"/robotis/Data/mp3/%s\" &", filename);
        system(filepath);
        snprintf(response, sizeof(response), "OK: say %s\n", filename);
        send_response(client_fd, response);

    } else if (strcmp(cmd, "LOG_START") == 0) {
        log_start(client_fd);

    } else if (strcmp(cmd, "LOG_STOP") == 0) {
        log_stop(client_fd);

    } else if (strcmp(cmd, "LOG_PARAMS") == 0) {
        Walking *w = Walking::GetInstance();
        char buf[1024];
        int n = snprintf(buf, sizeof(buf),
            "OK: Walking Parameters\n"
            "  PERIOD_TIME=%.1f  DSP_RATIO=%.2f  STEP_FB_RATIO=%.2f\n"
            "  X_OFFSET=%.1f  Y_OFFSET=%.1f  Z_OFFSET=%.1f\n"
            "  A_OFFSET=%.1f  P_OFFSET=%.1f  R_OFFSET=%.1f\n"
            "  Z_MOVE_AMPLITUDE=%.1f\n"
            "  Y_SWAP_AMPLITUDE=%.1f  Z_SWAP_AMPLITUDE=%.1f\n"
            "  HIP_PITCH_OFFSET=%.1f  PELVIS_OFFSET=%.1f\n"
            "  ARM_SWING_GAIN=%.2f\n"
            "  BALANCE_ENABLE=%d\n"
            "  BALANCE_KNEE=%.2f  ANKLE_PITCH=%.2f  HIP_ROLL=%.2f  ANKLE_ROLL=%.2f\n"
            "  P_GAIN=%d  I_GAIN=%d  D_GAIN=%d\n"
            "  X_MOVE_AMP=%.1f  Y_MOVE_AMP=%.1f  A_MOVE_AMP=%.1f\n",
            w->PERIOD_TIME, w->DSP_RATIO, w->STEP_FB_RATIO,
            w->X_OFFSET, w->Y_OFFSET, w->Z_OFFSET,
            w->A_OFFSET, w->P_OFFSET, w->R_OFFSET,
            w->Z_MOVE_AMPLITUDE,
            w->Y_SWAP_AMPLITUDE, w->Z_SWAP_AMPLITUDE,
            w->HIP_PITCH_OFFSET, w->PELVIS_OFFSET,
            w->ARM_SWING_GAIN,
            w->BALANCE_ENABLE ? 1 : 0,
            w->BALANCE_KNEE_GAIN, w->BALANCE_ANKLE_PITCH_GAIN,
            w->BALANCE_HIP_ROLL_GAIN, w->BALANCE_ANKLE_ROLL_GAIN,
            w->P_GAIN, w->I_GAIN, w->D_GAIN,
            w->X_MOVE_AMPLITUDE, w->Y_MOVE_AMPLITUDE, w->A_MOVE_AMPLITUDE);
        send(client_fd, buf, n, 0);

    } else if (strcmp(cmd, "SERVO_CHECK") == 0) {
        // Read torque enable, present position, and load from all servos
        char buf[4096];
        int n = 0;
        n += snprintf(buf + n, sizeof(buf) - n, "OK: Servo status\n");
        n += snprintf(buf + n, sizeof(buf) - n, "ID  Name      Torque  Goal    Pos     Err     Load  PGain TqLim\n");
        for (int id = 1; id < JointData::NUMBER_OF_JOINTS; id++) {
            int error = 0;
            int torque_on = 0;
            cm730.ReadByte(id, MX28::P_TORQUE_ENABLE, &torque_on, &error);
            int goal_val = 0, pos_val = 0, load_val = 0;
            int p_gain = 0, torque_limit = 0;
            cm730.ReadWord(id, MX28::P_GOAL_POSITION_L, &goal_val, &error);
            cm730.ReadWord(id, MX28::P_PRESENT_POSITION_L, &pos_val, &error);
            cm730.ReadWord(id, MX28::P_PRESENT_LOAD_L, &load_val, &error);
            cm730.ReadByte(id, MX28::P_P_GAIN, &p_gain, &error);
            cm730.ReadWord(id, MX28::P_TORQUE_LIMIT_L, &torque_limit, &error);
            double goal_deg = (goal_val - 2048) * 0.088;
            double pos_deg = (pos_val - 2048) * 0.088;
            double err_deg = (pos_val - goal_val) * 0.088;
            int load_mag = load_val & 0x3FF;
            n += snprintf(buf + n, sizeof(buf) - n,
                "%2d  %-8s  %s    %6.1f  %6.1f  %5.1f  %4d  %3d   %4d\n",
                id, JOINT_SHORT[id], torque_on ? "ON " : "OFF",
                goal_deg, pos_deg, err_deg, load_mag, p_gain, torque_limit);
        }
        send(client_fd, buf, n, 0);

    } else if (strcmp(cmd, "TORQUE_ON") == 0) {
        // Stop motion timer to prevent it from immediately overwriting goals
        MotionManager::GetInstance()->SetEnable(false);
        usleep(20000);  // let current cycle finish

        int ok = 0, fail = 0;
        // Phase 1: disable torque on all servos to clear alarm latch
        for (int id = 1; id < JointData::NUMBER_OF_JOINTS; id++) {
            int error = 0;
            cm730.WriteByte(id, MX28::P_TORQUE_ENABLE, 0, &error);
            // Disable overload shutdown (keep overheating protection)
            // Default Alarm Shutdown = 0x24 (overheating + overload)
            // Set to 0x04 (overheating only) so overload won't disable torque
            cm730.WriteByte(id, MX28::P_ALARM_SHUTDOWN, 0x04, &error);
        }
        usleep(50000);  // 50ms for servos to clear alarm state

        // Phase 2: reset torque limit, set goal=current, re-enable
        for (int id = 1; id < JointData::NUMBER_OF_JOINTS; id++) {
            int error = 0;
            cm730.WriteWord(id, MX28::P_TORQUE_LIMIT_L, 1023, &error);
            int cur_pos = 0;
            cm730.ReadWord(id, MX28::P_PRESENT_POSITION_L, &cur_pos, &error);
            cm730.WriteWord(id, MX28::P_GOAL_POSITION_L, cur_pos, &error);
            MotionStatus::m_CurrentJoints.SetValue(id, cur_pos);
            MotionStatus::m_CurrentJoints.SetEnable(id, true);
            Action::GetInstance()->m_Joint.SetValue(id, MX28::Value2Angle(cur_pos));
            Action::GetInstance()->m_Joint.SetEnable(id, true);
            if (cm730.WriteByte(id, MX28::P_TORQUE_ENABLE, 1, &error) == CM730::SUCCESS) {
                ok++;
            } else {
                fail++;
            }
        }

        // Re-enable motion system - now Action module holds current positions
        MotionManager::GetInstance()->SetEnable(true);

        // Play SIT to smoothly interpolate from current to sit pose
        Action::GetInstance()->Start(15);
        snprintf(response, sizeof(response), "OK: torque reset on %d servos (%d failed), playing SIT\n", ok, fail);
        send_response(client_fd, response);

    } else {
        snprintf(response, sizeof(response), "ERR: unknown command '%s'\n", cmd);
        send_response(client_fd, response);
    }
}

int main(void) {
    signal(SIGABRT, &sighandler);
    signal(SIGTERM, &sighandler);
    signal(SIGQUIT, &sighandler);
    signal(SIGINT, &sighandler);
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);

    printf("=== Bill Control Server ===\n");
    printf("Initializing...\n");

    minIni* ini = new minIni(INI_FILE_PATH);

    //////////////////// Framework Initialize ////////////////////////////
    if (MotionManager::GetInstance()->Initialize(&cm730) == false) {
        linux_cm730.SetPortName(U2D_DEV_NAME1);
        if (MotionManager::GetInstance()->Initialize(&cm730) == false) {
            printf("FATAL: Cannot initialize Motion Manager!\n");
            return 1;
        }
    }
    printf("[OK] Motion Manager initialized\n");

    // Load walking settings from ini
    Walking::GetInstance()->LoadINISettings(ini);
    Head::GetInstance()->LoadINISettings(ini);

    // Add motion modules
    MotionManager::GetInstance()->AddModule((MotionModule*)Action::GetInstance());
    MotionManager::GetInstance()->AddModule((MotionModule*)Head::GetInstance());
    MotionManager::GetInstance()->AddModule((MotionModule*)Walking::GetInstance());

    // Start motion timer (handles servo communication at 125Hz)
    LinuxMotionTimer *motion_timer = new LinuxMotionTimer(MotionManager::GetInstance());
    motion_timer->Start();

    MotionManager::GetInstance()->LoadINISettings(ini);
    printf("[OK] Motion timer started\n");

    // Load motion file
    if (Action::GetInstance()->LoadFile((char*)MOTION_FILE_PATH) == false) {
        printf("FATAL: Cannot load motion file!\n");
        return 1;
    }
    printf("[OK] Motion file loaded (%s)\n", MOTION_FILE_PATH);

    //////////////////// Camera ////////////////////////////
    // Camera streaming handled by separate cam_stream.py process on port 8080
    // Start it with: sudo python ~/bill_control/cam_stream.py &
    printf("[INFO] Camera handled by separate cam_stream.py (port 8080)\n");
    init_camera_controls();
    /////////////////////////////////////////////////////////////////////

    // Enable motion and stand up
    Action::GetInstance()->m_Joint.SetEnableBody(true, true);
    MotionManager::GetInstance()->SetEnable(true);

    Action::GetInstance()->Start(15);  // Start sitting
    while (Action::GetInstance()->IsRunning()) usleep(8000);
    printf("[OK] Ready (sitting)\n");

    // Create TCP server
    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        printf("FATAL: Cannot create socket!\n");
        return 1;
    }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(CONTROL_PORT);

    if (bind(server_fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        printf("FATAL: Cannot bind to port %d!\n", CONTROL_PORT);
        return 1;
    }

    listen(server_fd, 3);
    printf("[OK] Listening on port %d\n", CONTROL_PORT);
    printf("=== Ready for commands ===\n\n");

    // Main accept loop
    while (g_running) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        int client_fd = accept(server_fd, (struct sockaddr*)&client_addr, &client_len);
        if (client_fd < 0) continue;

        printf("Client connected: %s\n", inet_ntoa(client_addr.sin_addr));
        send_response(client_fd, "OK: Bill Control Server ready\n");

        char buf[512];
        while (g_running) {
            int n = recv(client_fd, buf, sizeof(buf) - 1, 0);
            if (n <= 0) break;
            buf[n] = 0;

            // Handle multiple commands separated by newlines
            char *line = strtok(buf, "\n");
            while (line) {
                handle_command(client_fd, line);
                line = strtok(NULL, "\n");
            }
        }

        printf("Client disconnected\n");
        close(client_fd);
    }

    // Cleanup
    printf("\nShutting down...\n");
    if (g_logging) {
        g_logging = false;
        pthread_join(g_log_thread, NULL);
        fclose(g_log_file);
        g_log_file = NULL;
        printf("[LOG] Log saved to %s\n", g_log_path);
    }
    Walking::GetInstance()->Stop();
    while (Walking::GetInstance()->IsRunning()) usleep(8000);

    Action::GetInstance()->m_Joint.SetEnableBody(true, true);
    Action::GetInstance()->Start(15); // Sit down
    while (Action::GetInstance()->IsRunning()) usleep(8000);

    close(server_fd);
    delete ini;
    printf("Done.\n");
    return 0;
}
