/**
 * @file example_enumerate.cpp
 * @brief 串口枚举与热插拔监听示例
 *
 * 用法: example_enumerate [-v] [--watch]
 * 选项: -v        显示详细信息（硬件ID、厂商、序列号、USB VID/PID）
 *       --watch   进入监听模式，实时显示串口插拔事件（Ctrl+C 退出）
 */

#include "SerialPort.h"

#include <atomic>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

std::atomic<bool> g_running{true};

void handleSignal(int) {
    g_running.store(false);
}

/// 计算终端显示宽度：CJK 与全角标点按 2 列计
size_t displayWidth(const std::string& text) {
    size_t width = 0;
    for (size_t i = 0; i < text.size();) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if (c < 0x80) {
            ++width;
            ++i;
            continue;
        }
        // 统计 UTF-8 序列长度
        size_t length = 1;
        if ((c & 0xE0) == 0xC0) length = 2;
        else if ((c & 0xF0) == 0xE0) length = 3;
        else if ((c & 0xF8) == 0xF0) length = 4;
        width += (length >= 3) ? 2 : 1;
        i += length;
    }
    return width;
}

std::string padRight(const std::string& text, size_t width) {
    const size_t current = displayWidth(text);
    return current >= width ? text : text + std::string(width - current, ' ');
}

std::string formatUsbIds(const csp::PortInfo& port) {
    if (!port.isUsb || (port.vid == 0 && port.pid == 0)) {
        return {};
    }
    std::ostringstream oss;
    oss << std::hex << std::uppercase << std::setw(4) << std::setfill('0') << port.vid
        << ":" << std::setw(4) << port.pid << std::dec;
    return oss.str();
}

void printPorts(const std::vector<csp::PortInfo>& ports, bool verbose) {
    if (ports.empty()) {
        std::cout << "未发现任何串口" << std::endl;
        return;
    }

    std::cout << padRight("端口名称", 18) << padRight("描述", 34)
              << padRight("USB ID", 12) << padRight("状态", 10);
    if (verbose) {
        std::cout << padRight("厂商", 18) << "序列号";
    }
    std::cout << std::endl;
    std::cout << std::string(verbose ? 110 : 74, '-') << std::endl;

    for (const auto& port : ports) {
        std::cout << padRight(port.portName, 18)
                  << padRight(port.description.empty() ? "-" : port.description, 34)
                  << padRight(formatUsbIds(port).empty() ? "-" : formatUsbIds(port), 12)
                  << padRight(port.isAvailable ? "可用" : "占用", 10);
        if (verbose) {
            std::cout << padRight(port.manufacturer.empty() ? "-" : port.manufacturer, 18)
                      << (port.serialNumber.empty() ? "-" : port.serialNumber);
        }
        std::cout << std::endl;
    }

    size_t availableCount = 0;
    for (const auto& port : ports) {
        if (port.isAvailable) {
            ++availableCount;
        }
    }
    std::cout << "\n可用端口: " << availableCount << " / " << ports.size() << std::endl;
}

void printUsage(const char* program) {
    std::cout << "用法: " << program << " [-v] [--watch]" << std::endl;
    std::cout << "  -v       显示详细信息（硬件ID、厂商、序列号、USB VID/PID）" << std::endl;
    std::cout << "  --watch  监听串口插拔事件，Ctrl+C 退出" << std::endl;
}

void watchLoop(bool verbose) {
    csp::PortWatcher watcher(csp::Duration(500));
    watcher.setCallback([verbose](csp::PortChangeType change, const csp::PortInfo& info) {
        const char* label = (change == csp::PortChangeType::Added) ? "[插入] " : "[移除] ";
        std::cout << label << info.portName;
        if (!info.description.empty()) {
            std::cout << " (" << info.description << ")";
        }
        const std::string ids = formatUsbIds(info);
        if (!ids.empty()) {
            std::cout << " USB " << ids;
        }
        if (verbose && !info.serialNumber.empty()) {
            std::cout << " SN=" << info.serialNumber;
        }
        std::cout << std::endl;
    });

    auto started = watcher.start();
    if (!started) {
        std::cerr << "启动监听失败: " << started.errorMessage() << std::endl;
        return;
    }

    std::cout << "\n开始监听串口热插拔（轮询间隔 "
              << watcher.pollInterval().count() << " ms），按 Ctrl+C 退出..." << std::endl;

    while (g_running.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    watcher.stop();
    std::cout << "监听已停止" << std::endl;
}

} // namespace

int main(int argc, char* argv[]) {
    std::cout << "CSerialPort 串口枚举示例" << std::endl;
    std::cout << "版本: " << csp::SerialPort::version() << std::endl;
    std::cout << "========================" << std::endl;

    bool verbose = false;
    bool watch = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-v" || arg == "--verbose") {
            verbose = true;
        } else if (arg == "--watch") {
            watch = true;
        } else if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return 0;
        }
    }

    std::signal(SIGINT, handleSignal);

    // 默认 probeAvailability=false：不打开端口，因此不会改变 DTR/RTS 电平，
    // 可避免 Arduino/ESP32 等板卡被反复复位。
    auto ports = csp::SerialPort::enumerate(false);
    std::cout << "\n发现 " << ports.size() << " 个串口:\n" << std::endl;
    printPorts(ports, verbose);

    // 需要精确的占用状态时才探测（会短暂打开端口）
    ports = csp::SerialPort::enumerate(true);
    std::cout << "\n探测实际占用状态后:" << std::endl;
    printPorts(ports, verbose);

    // 演示按 VID/PID 自动定位设备
    struct KnownDevice {
        const char* name;
        uint16_t vid;
        uint16_t pid;
    };
    static const KnownDevice knownDevices[] = {
        {"CH340/CH341", 0x1A86, 0x7523},
        {"CH9102", 0x1A86, 0x55D4},
        {"CP210x", 0x10C4, 0xEA60},
        {"FTDI FT232", 0x0403, 0x6001},
        {"PL2303", 0x067B, 0x2303},
    };

    std::cout << "\n常见 USB 转串口设备识别:" << std::endl;
    bool foundAny = false;
    for (const auto& device : knownDevices) {
        auto match = csp::SerialPort::findByVidPid(device.vid, device.pid);
        if (match) {
            std::cout << "  " << device.name << " -> " << match->portName;
            if (!match->serialNumber.empty()) {
                std::cout << " (SN: " << match->serialNumber << ")";
            }
            std::cout << std::endl;
            foundAny = true;
        }
    }
    if (!foundAny) {
        std::cout << "  未检测到已知型号的 USB 转串口设备" << std::endl;
    }

    std::string testPort;
#if CSERIALPORT_PLATFORM_WINDOWS
    testPort = "COM1";
#else
    testPort = "/dev/ttyUSB0";
#endif
    std::cout << "\n检查串口 " << testPort << " 是否存在: "
              << (csp::SerialPort::exists(testPort) ? "是" : "否") << std::endl;

    if (watch) {
        watchLoop(verbose);
    }

    return 0;
}