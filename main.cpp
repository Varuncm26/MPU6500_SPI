#include "mpu6500.h"
#include <opencv2/opencv.hpp>
#include <iostream>
#include <fstream>
#include <string>
#include <cmath>
#include <chrono>

#include <fcntl.h>
#include <unistd.h>
#include <poll.h>

// Jetson Nano Physical Pin 15 is generally GPIO 149
#define INT_GPIO_PIN "149" 

using namespace std;
using namespace cv;

// --- GPIO Interrupt Helper Functions ---
bool setup_gpio_interrupt() {
    // Export GPIO
    ofstream exportFile("/sys/class/gpio/export");
    if (exportFile.is_open()) {
        exportFile << INT_GPIO_PIN;
        exportFile.close();
    } // Ignore if already exported

    // Set direction to input
    string dirPath = "/sys/class/gpio/gpio" + string(INT_GPIO_PIN) + "/direction";
    ofstream dirFile(dirPath);
    if (!dirFile.is_open()) return false;
    dirFile << "in";
    dirFile.close();

    // Set edge to rising (trigger on low-to-high transition)
    string edgePath = "/sys/class/gpio/gpio" + string(INT_GPIO_PIN) + "/edge";
    ofstream edgeFile(edgePath);
    if (!edgeFile.is_open()) return false;
    edgeFile << "rising";
    edgeFile.close();

    return true;
}

// --- 3D Cube Projection Helper ---
void draw3DCube(Mat& img, float pitch, float roll) {
    // Define a simple 3D cube's vertices
    vector<Point3f> vertices = {
        {-1, -1, -1}, { 1, -1, -1}, { 1,  1, -1}, {-1,  1, -1},
        {-1, -1,  1}, { 1, -1,  1}, { 1,  1,  1}, {-1,  1,  1}
    };

    // Convert angles from degrees to radians for math functions
    float p_rad = pitch * CV_PI / 180.0;
    float r_rad = roll  * CV_PI / 180.0;

    // Rotation Matrices
    Mat Rx = (Mat_<float>(3, 3) << 
              1, 0, 0, 
              0, cos(p_rad), -sin(p_rad), 
              0, sin(p_rad), cos(p_rad));
              
    Mat Ry = (Mat_<float>(3, 3) << 
              cos(r_rad), 0, sin(r_rad), 
              0, 1, 0, 
              -sin(r_rad), 0, cos(r_rad));

    // Combine rotations
    Mat R = Rx * Ry;

    vector<Point2f> projected(8);
    int scale = 100; // Size of the cube
    Point2f center(img.cols / 2, img.rows / 2);

    for (int i = 0; i < 8; i++) {
        Mat v = (Mat_<float>(3, 1) << vertices[i].x, vertices[i].y, vertices[i].z);
        Mat rotated = R * v;
        
        // Orthographic projection to 2D
        float x = rotated.at<float>(0, 0);
        float y = rotated.at<float>(1, 0);
        
        projected[i] = Point2f(x * scale + center.x, y * scale + center.y);
    }

    // Edges of the cube to draw lines
    int edges[12][2] = {
        {0,1}, {1,2}, {2,3}, {3,0}, // Bottom face
        {4,5}, {5,6}, {6,7}, {7,4}, // Top face
        {0,4}, {1,5}, {2,6}, {3,7}  // Connecting pillars
    };

    img.setTo(Scalar(30, 30, 30)); // Dark gray background
    
    // Draw edges
    for (int i = 0; i < 12; i++) {
        line(img, projected[edges[i][0]], projected[edges[i][1]], Scalar(0, 255, 0), 2, LINE_AA);
    }
    
    // Overlay text
    putText(img, "Pitch: " + to_string((int)pitch), Point(20, 30), FONT_HERSHEY_SIMPLEX, 0.8, Scalar(255, 255, 255), 2);
    putText(img, "Roll: " + to_string((int)roll), Point(20, 60), FONT_HERSHEY_SIMPLEX, 0.8, Scalar(255, 255, 255), 2);
}

int main() {
    // 1. Setup GPIO Interrupt
    if (!setup_gpio_interrupt()) {
        cerr << "Failed to configure GPIO " << INT_GPIO_PIN << " for interrupt!" << endl;
        return -1;
    }

    string valuePath = "/sys/class/gpio/gpio" + string(INT_GPIO_PIN) + "/value";
    int gpio_fd = open(valuePath.c_str(), O_RDONLY);
    if (gpio_fd < 0) {
        cerr << "Failed to open GPIO value file." << endl;
        return -1;
    }

    // 2. Initialize MPU6500 via SPI
    mpu6500_handle_t imu;
    mpu6500_config_t cfg;
    cfg.spi_dev    = "/dev/spidev0.0";
    cfg.clock_hz   = 8000000;
    cfg.gyro_fs    = MPU6500_GYRO_FS_500DPS;
    cfg.accel_fs   = MPU6500_ACCEL_FS_4G;
    cfg.dlpf       = MPU6500_DLPF_41HZ;
    cfg.adlpf      = MPU6500_ADLPF_41HZ;
    cfg.smplrt_div = 9; // 1kHz / (1+9) = 100Hz ODR

    if (mpu6500_init(&imu, &cfg) != MPU6500_OK) {
        cerr << "MPU6500 Initialization failed!" << endl;
        return -1;
    }
    cout << "MPU6500 Initialized. Waiting for interrupts..." << endl;

    // OpenCV Setup
    Mat frame(500, 500, CV_8UC3);
    namedWindow("MPU6500 3D Tilt", WINDOW_AUTOSIZE);

    // Filter Variables
    float pitch = 0.0f, roll = 0.0f;
    auto last_time = chrono::steady_clock::now();

    // Polling setup for hardware interrupt
    struct pollfd pfd;
    pfd.fd = gpio_fd;
    pfd.events = POLLPRI; // Trigger on priority data (edge interrupt)

    // Dummy read to clear initial state
    char c;
    read(gpio_fd, &c, 1);

    while (true) {
        // Wait indefinitely (-1) for the hardware interrupt
        lseek(gpio_fd, 0, SEEK_SET);
        int ret = poll(&pfd, 1, -1);

        if (ret > 0 && (pfd.revents & POLLPRI)) {
            // Clear interrupt buffer
            read(gpio_fd, &c, 1);

            // 3. Read SPI Data
            mpu6500_data_t data;
            if (mpu6500_read_data(&imu, &data) == MPU6500_OK) {
                
                // 4. Calculate Orientation/Tilt
                auto current_time = chrono::steady_clock::now();
                float dt = chrono::duration<float>(current_time - last_time).count();
                last_time = current_time;

                // Accel Angles (Degrees)
                float accel_pitch = atan2(data.ay, sqrt(data.ax * data.ax + data.az * data.az)) * 180.0 / CV_PI;
                float accel_roll  = atan2(-data.ax, data.az) * 180.0 / CV_PI;

                // Complementary Filter
                // Alpha = tau / (tau + dt), typical tau = 0.98
                float alpha = 0.96f; 
                pitch = alpha * (pitch + data.gx * dt) + (1.0f - alpha) * accel_pitch;
                roll  = alpha * (roll  + data.gy * dt) + (1.0f - alpha) * accel_roll;

                // 5. Visualize in OpenCV
                draw3DCube(frame, pitch, roll);
                imshow("MPU6500 3D Tilt", frame);

                if (waitKey(1) == 27) { // Exit on 'ESC'
                    break;
                }
            }
        }
    }

    close(gpio_fd);
    mpu6500_deinit(&imu);
    return 0;
}
