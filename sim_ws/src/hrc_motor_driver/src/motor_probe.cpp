#include <csignal>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <chrono>
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#include "hrc_motor_driver/backend_lock.hpp"

static volatile std::sig_atomic_t running = 1;
static void stop(int) { running = 0; }

int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "Usage: motor_probe PORT ID\nZero-command FOC feedback only; support limbs and verify physical E-stop first.\n";
    return 2;
  }
  try {
    size_t consumed = 0;
    int id = std::stoi(argv[2], &consumed);
    if (consumed != std::string(argv[2]).size() || id < 0 || id > 14)
      throw std::runtime_error("ID must be 0..14 (never broadcast)");
    hrc::BackendLock lock;
    SerialPort serial(argv[1], 16, 4000000, 1000);
    MotorCmd cmd{};
    cmd.motorType = MotorType::GO_M8010_6;
    cmd.id = id;
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::FOC);
    cmd.q = cmd.dq = cmd.tau = cmd.kp = cmd.kd = 0;
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    std::cout << "Zero-command probe at 20 Hz. Ctrl+C to exit. Rotor-side SI units.\n";
    while (running) {
      MotorData data{};
      data.motorType = cmd.motorType;
      if (!serial.sendRecv(&cmd, &data) || !data.correct || data.motor_id != id ||
          !std::isfinite(data.q) || !std::isfinite(data.dq) || !std::isfinite(data.tau))
        throw std::runtime_error("Missing/corrupt/wrong-ID response; check supported setup, ID, wiring and power");
      std::cout << "id=" << static_cast<int>(data.motor_id) << " rotor_q=" << data.q
                << " rotor_dq=" << data.dq << " rotor_tau=" << data.tau
                << " temperature_c=" << data.temp << " error=" << data.merror << std::endl;
      if (data.merror) throw std::runtime_error("Motor reports error; stop and consult vendor manual");
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    MotorData final_data{};
    final_data.motorType = cmd.motorType;
    serial.sendRecv(&cmd, &final_data);
  } catch (const std::exception &error) { std::cerr << error.what() << '\n'; return 1; }
  return 0;
}
