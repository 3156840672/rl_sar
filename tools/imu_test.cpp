/*
 * imu_test.cpp - Standalone DM IMU test tool.
 *
 * Build:  g++ -std=c++17 -O2 tools/imu_test.cpp -o imu_test
 * Usage:  ./imu_test [/dev/ttyACM0] [baud]
 *
 * Prints: quaternion [w,x,y,z], gyro, accel, RPY [deg]
 * at ~5 Hz.  Press Ctrl+C to exit.
 */

#include <iostream>
#include <iomanip>
#include <cmath>
#include <cstring>
#include <vector>
#include <algorithm>
#include <array>

#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <csignal>
#include <sys/select.h>

static const uint16_t CRC16_TABLE[256] = {
    0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF,
    0x1231,0x0210,0x3273,0x2252,0x52B5,0x4294,0x72F7,0x62D6,0x9339,0x8318,0xB37B,0xA35A,0xD3BD,0xC39C,0xF3FF,0xE3DE,
    0x2462,0x3443,0x0420,0x1401,0x64E6,0x74C7,0x44A4,0x5485,0xA56A,0xB54B,0x8528,0x9509,0xE5EE,0xF5CF,0xC5AC,0xD58D,
    0x3653,0x2672,0x1611,0x0630,0x76D7,0x66F6,0x5695,0x46B4,0xB75B,0xA77A,0x9719,0x8738,0xF7DF,0xE7FE,0xD79D,0xC7BC,
    0x48C4,0x58E5,0x6886,0x78A7,0x0840,0x1861,0x2802,0x3823,0xC9CC,0xD9ED,0xE98E,0xF9AF,0x8948,0x9969,0xA90A,0xB92B,
    0x5AF5,0x4AD4,0x7AB7,0x6A96,0x1A71,0x0A50,0x3A33,0x2A12,0xDBFD,0xCBDC,0xFBBF,0xEB9E,0x9B79,0x8B58,0xBB3B,0xAB1A,
    0x6CA6,0x7C87,0x4CE4,0x5CC5,0x2C22,0x3C03,0x0C60,0x1C41,0xEDAE,0xFD8F,0xCDEC,0xDDCD,0xAD2A,0xBD0B,0x8D68,0x9D49,
    0x7E97,0x6EB6,0x5ED5,0x4EF4,0x3E13,0x2E32,0x1E51,0x0E70,0xFF9F,0xEFBE,0xDFDD,0xCFFC,0xBF1B,0xAF3A,0x9F59,0x8F78,
    0x9188,0x81A9,0xB1CA,0xA1EB,0xD10C,0xC12D,0xF14E,0xE16F,0x1080,0x00A1,0x30C2,0x20E3,0x5004,0x4025,0x7046,0x6067,
    0x83B9,0x9398,0xA3FB,0xB3DA,0xC33D,0xD31C,0xE37F,0xF35E,0x02B1,0x1290,0x22F3,0x32D2,0x4235,0x5214,0x6277,0x7256,
    0xB5EA,0xA5CB,0x95A8,0x8589,0xF56E,0xE54F,0xD52C,0xC50D,0x34E2,0x24C3,0x14A0,0x0481,0x7466,0x6447,0x5424,0x4405,
    0xA7DB,0xB7FA,0x8799,0x97B8,0xE75F,0xF77E,0xC71D,0xD73C,0x26D3,0x36F2,0x0691,0x16B0,0x6657,0x7676,0x4615,0x5634,
    0xD94C,0xC96D,0xF90E,0xE92F,0x99C8,0x89E9,0xB98A,0xA9AB,0x5844,0x4865,0x7806,0x6827,0x18C0,0x08E1,0x3882,0x28A3,
    0xCB7D,0xDB5C,0xEB3F,0xFB1E,0x8BF9,0x9BD8,0xABBB,0xBB9A,0x4A75,0x5A54,0x6A37,0x7A16,0x0AF1,0x1AD0,0x2AB3,0x3A92,
    0xFD2E,0xED0F,0xDD6C,0xCD4D,0xBDAA,0xAD8B,0x9DE8,0x8DC9,0x7C26,0x6C07,0x5C64,0x4C45,0x3CA2,0x2C83,0x1CE0,0x0CC1,
    0xEF1F,0xFF3E,0xCF5D,0xDF7C,0xAF9B,0xBFBA,0x8FD9,0x9FF8,0x6E17,0x7E36,0x4E55,0x5E74,0x2E93,0x3EB2,0x0ED1,0x1EF0
};

static uint16_t dm_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        uint8_t idx = ((crc >> 8) ^ data[i]) & 0xFF;
        crc = ((crc << 1) ^ CRC16_TABLE[idx]) & 0xFFFF;
    }
    return crc;
}

static void euler_to_quat(float roll, float pitch, float yaw,
                          float &qw, float &qx, float &qy, float &qz) {
    float cy = std::cos(yaw*0.5f), sy = std::sin(yaw*0.5f);
    float cp = std::cos(pitch*0.5f), sp = std::sin(pitch*0.5f);
    float cr = std::cos(roll*0.5f), sr = std::sin(roll*0.5f);
    qw = cr*cp*cy + sr*sp*sy;
    qx = sr*cp*cy - cr*sp*sy;
    qy = cr*sp*cy + sr*cp*sy;
    qz = cr*cp*sy - sr*sp*cy;
}

static int serial_open(const char *device, int baud) {
    int fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { std::cerr << "Cannot open " << device << ": " << strerror(errno) << "\n"; return -1; }
    struct termios tty; memset(&tty, 0, sizeof(tty)); tcgetattr(fd, &tty);
    speed_t sp;
    switch (baud) { case 921600:sp=B921600;break; case 115200:sp=B115200;break; default:close(fd);return-1; }
    cfsetospeed(&tty, sp); cfsetispeed(&tty, sp);
    tty.c_cflag &= ~PARENB; tty.c_cflag &= ~CSTOPB; tty.c_cflag &= ~CSIZE; tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS; tty.c_cflag |= CREAD | CLOCAL;
    tty.c_lflag &= ~(ICANON|ECHO|ECHOE|ISIG);
    tty.c_iflag &= ~(IXON|IXOFF|IXANY|ICRNL|INLCR);
    tty.c_oflag &= ~OPOST;
    tty.c_cc[VMIN]=0; tty.c_cc[VTIME]=1;
    tcsetattr(fd, TCSANOW, &tty);
    return fd;
}

volatile sig_atomic_t g_running = 1;
void sigint_handler(int) { g_running = 0; }

int main(int argc, char **argv) {
    const char *device = (argc>=2) ? argv[1] : "/dev/ttyACM0";
    int baud = (argc>=3) ? atoi(argv[2]) : 921600;

    signal(SIGINT, sigint_handler);
    int fd = serial_open(device, baud);
    if (fd < 0) return 1;

    std::cout << "DM IMU test: " << device << " @ " << baud << "\nCtrl+C to exit.\n\n"
              << std::fixed << std::setprecision(3);

    std::vector<uint8_t> buf; buf.reserve(4096);
    float rpy[3]={0}, gyro[3]={0}, acc[3]={0};
    uint8_t raw[1024];
    int frame_cnt = 0, ok_cnt = 0, crc_err = 0, raw_bytes = 0;
    const uint8_t HDR0=0x55, HDR1=0xAA, TAIL=0x0A;

    while (g_running) {
        int n = read(fd, raw, sizeof(raw));
        if (n > 0) { buf.insert(buf.end(), raw, raw+n); raw_bytes += n; }

        while (buf.size() >= 19) {
            auto it = std::search(buf.begin(), buf.end(),
                std::begin(std::array<uint8_t,2>{HDR0,HDR1}),
                std::end(std::array<uint8_t,2>{HDR0,HDR1}));
            if (it == buf.end()) { buf.clear(); break; }
            buf.erase(buf.begin(), it);
            if (buf.size() < 19) break;
            if (buf[18] != TAIL) { buf.erase(buf.begin()); continue; }
            uint8_t rid = buf[3];
            if (rid<1 || rid>3) { buf.erase(buf.begin()); continue; }

            uint16_t crc_calc = dm_crc16(buf.data(), 16);
            uint16_t crc_wire = buf[16] | (buf[17]<<8);
            if (crc_calc != crc_wire) {
                crc_calc = dm_crc16(buf.data()+2, 14);
                if (crc_calc != crc_wire) { crc_err++; buf.erase(buf.begin()); continue; }
            }

            float f1,f2,f3;
            memcpy(&f1,&buf[4],4); memcpy(&f2,&buf[8],4); memcpy(&f3,&buf[12],4);
            if (rid==1) { rpy[0]=f1; rpy[1]=f2; rpy[2]=f3; }
            else if (rid==2) { gyro[0]=f1; gyro[1]=f2; gyro[2]=f3; }
            else if (rid==3) { acc[0]=f1; acc[1]=f2; acc[2]=f3; }
            buf.erase(buf.begin(), buf.begin()+19);
            ok_cnt++; frame_cnt++;
        }

        if (frame_cnt >= 40) {  // ~5 Hz print
            float r=rpy[0]*M_PI/180.0f, p=rpy[1]*M_PI/180.0f, y=rpy[2]*M_PI/180.0f;
            float qw,qx,qy,qz; euler_to_quat(r,p,y,qw,qx,qy,qz);
            std::cout << "\r\033[K"
                      << "Q=[" << qw << " " << qx << " " << qy << " " << qz << "] "
                      << "RPY=[" << rpy[0] << " " << rpy[1] << " " << rpy[2] << "] "
                      << "Gyro=[" << gyro[0] << " " << gyro[1] << " " << gyro[2] << "] "
                      << "Acc=["  << acc[0]  << " " << acc[1]  << " " << acc[2]  << "] "
                      << "ok=" << ok_cnt << " crc=" << crc_err
                      << std::flush;
            frame_cnt=0;
        }
        // Also print every ~1s if no frames, show raw bytes
        static int tick = 0;
        if (++tick % 200 == 0) {  // ~1 Hz
            std::cout << "\r\033[K[d] raw_bytes=" << raw_bytes
                      << " buf=" << buf.size()
                      << " ok=" << ok_cnt << " crc=" << crc_err;
            if (buf.size() >= 8) {
                std::cout << " raw=[";
                for (size_t i = 0; i < 8 && i < buf.size(); ++i)
                    std::cout << std::hex << (int)buf[i] << " ";
                std::cout << "]";
            }
            std::cout << std::dec << std::flush;
        }
        usleep(5000);
    }

    close(fd);
    std::cout << "\nDone.\n";
    return 0;
}
