/**
 * @file test_loopback.cpp
 * @brief 串口回环/实机测试（不会在 CI 中自动运行）
 *
 * 用法:
 *   test_loopback [端口A] [端口B]
 *
 * 如果不传参数，程序会自动查找两个可用串口；若只有一个可用串口，
 * 则做单端口自测（打开/配置/清空/统计等不依赖对端的功能）。
 *
 * 说明: 该测试需要真实串口设备，因此由 CMake 单独注册为 ctest 用例
 *       "SerialPortLoopback"，并使用标签 manual 排除在默认运行之外。
 */

#include "SerialPort.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <iostream>
#include <sstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

int g_passed = 0;
int g_failed = 0;
int g_skipped = 0;

void check(bool condition, const std::string& name, const std::string& detail = {}) {
    if (condition) {
        std::cout << "  [PASS] " << name << std::endl;
        ++g_passed;
    } else {
        std::cout << "  [FAIL] " << name;
        if (!detail.empty()) {
            std::cout << " -> " << detail;
        }
        std::cout << std::endl;
        ++g_failed;
    }
}

void skip(const std::string& name, const std::string& reason) {
    std::cout << "  [SKIP] " << name << " (" << reason << ")" << std::endl;
    ++g_skipped;
}

std::string describe(const csp::PortInfo& info) {
    std::ostringstream oss;
    oss << info.portName;
    if (!info.description.empty()) {
        oss << " (" << info.description << ")";
    }
    return oss.str();
}

std::string hexPreview(const csp::ByteBuffer& data, size_t maxBytes = 32) {
    std::ostringstream oss;
    const size_t count = std::min(data.size(), maxBytes);
    for (size_t i = 0; i < count; ++i) {
        if (i > 0) oss << ' ';
        oss << std::hex << static_cast<int>(data[i]) << std::dec;
    }
    if (data.size() > maxBytes) {
        oss << " ...";
    }
    return oss.str();
}

/// 在 timeout 内读取直到累计 size 字节，返回实际读到的数据
csp::ByteBuffer readAtLeast(csp::SerialPort& port, size_t size, csp::Duration timeout) {
    csp::ByteBuffer total;
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (total.size() < size && std::chrono::steady_clock::now() < deadline) {
        auto remaining = std::chrono::duration_cast<csp::Duration>(
            deadline - std::chrono::steady_clock::now());
        if (remaining.count() <= 0) {
            break;
        }
        auto chunk = port.read(size - total.size(), remaining);
        if (!chunk) {
            break;
        }
        total.insert(total.end(), chunk.value().begin(), chunk.value().end());
    }
    return total;
}

void testEnumeration() {
    std::cout << "\n[1] 枚举与设备信息" << std::endl;
    const auto ports = csp::SerialPort::enumerate(false);
    std::cout << "  发现 " << ports.size() << " 个串口" << std::endl;
    for (const auto& info : ports) {
        std::cout << "    - " << describe(info);
        if (info.isUsb) {
            std::ostringstream ids;
            ids << "  USB " << std::hex << info.vid << ":" << info.pid << std::dec;
            std::cout << ids.str();
        }
        if (!info.serialNumber.empty()) {
            std::cout << "  SN=" << info.serialNumber;
        }
        std::cout << std::endl;
    }
    check(true, "枚举不抛异常");

    // 排序应保持自然序
    bool sorted = true;
    for (size_t i = 1; i < ports.size(); ++i) {
        if (ports[i - 1].portName == ports[i].portName) {
            sorted = false;
        }
    }
    check(sorted, "枚举结果无重复端口");

    // 元信息：USB 设备应解析出 VID/PID
    for (const auto& info : ports) {
        if (info.isUsb) {
            check(info.vid != 0, "USB 设备 " + info.portName + " 解析到 VID");
            break;
        }
    }
}

void testSinglePort(const std::string& name) {
    std::cout << "\n[2] 单端口基础功能 (" << name << ")" << std::endl;
    csp::SerialPort port;
    csp::SerialConfig config = csp::SerialConfig::config_115200_8N1();
    config.readTimeout = csp::Duration(300);
    config.enableDTR = false;  // 避免复位目标板
    config.enableRTS = false;

    auto opened = port.open(name, config);
    if (!opened) {
        skip("打开端口", opened.errorMessage());
        return;
    }
    check(port.isOpen(), "打开端口");
    check(port.portName() == name, "portName 正确");

    check(port.isOpen() && port.config().getBaudRateValue() == 115200, "配置已生效");
    check(port.flush().hasValue(), "flush 成功");

    auto available = port.available();
    check(available.hasValue(), "available 可查询",
          available ? std::string() : available.errorMessage());

    // 关闭前不应有残留统计
    port.resetStatistics();
    check(port.statistics().getBytesReceived() == 0, "resetStatistics 清零接收计数");

    auto status = port.modemStatus();
    // 伪终端 / 部分虚拟串口驱动不实现 TIOCMGET，此时应明确报告 Unsupported
    if (status.hasValue()) {
        check(true, "modemStatus 可读取");
    } else if (status.error() == csp::ErrorCode::Unsupported) {
        skip("modemStatus 可读取", status.errorMessage());
    } else {
        check(false, "modemStatus 可读取", status.errorMessage());
    }
    if (status) {
        std::ostringstream oss;
        oss << "控制线 cts=" << status.value().cts << " dsr=" << status.value().dsr
            << " cd=" << status.value().cd << " ri=" << status.value().ri;
        std::cout << "    " << oss.str() << std::endl;
    }

    auto drain = port.drain(csp::Duration(500));
    check(drain.hasValue(), "drain 成功", drain.errorMessage());

    auto waitNone = port.waitForData(csp::Duration(20));
    check(waitNone.hasValue(), "waitForData 超时返回 0 而非错误",
          waitNone ? std::string() : waitNone.errorMessage());

    auto line = port.readLine(64, csp::Duration(50));
    check(line.error() == csp::ErrorCode::Timeout || line.hasValue(),
          "readLine 在无数据时返回超时");

    auto closed = port.close();
    check(closed.hasValue() && !port.isOpen(), "关闭端口");
}

void testLoopback(const std::string& writerName, const std::string& readerName) {
    std::cout << "\n[3] 双端口回环 (" << writerName << " -> " << readerName << ")" << std::endl;

    csp::SerialPort writer;
    csp::SerialPort reader;
    csp::SerialConfig config = csp::SerialConfig::config_115200_8N1();
    config.readTimeout = csp::Duration(500);
    config.enableDTR = false;
    config.enableRTS = false;

    auto openedWriter = writer.open(writerName, config);
    if (!openedWriter) {
        skip("打开写端", openedWriter.errorMessage());
        return;
    }
    auto openedReader = reader.open(readerName, config);
    if (!openedReader) {
        skip("打开读端", openedReader.errorMessage());
        return;
    }

    check(writer.flush().hasValue() && reader.flush().hasValue(), "清空缓冲区");
    reader.resetStatistics();
    writer.resetStatistics();

    // 1) 基本写入 + 读取
    const std::string payload = "CSerialPort-loopback-0123456789";
    auto written = writer.write(payload);
    check(written.hasValue() && written.value() == payload.size(), "写入完整数据",
          written ? std::to_string(written.value()) : written.errorMessage());

    auto received = readAtLeast(reader, payload.size(), csp::Duration(2000));
    check(received.size() == payload.size(),
          "读回全部数据",
          "expected " + std::to_string(payload.size()) + " got " + std::to_string(received.size()));
    check(std::string(received.begin(), received.end()) == payload, "数据内容一致");

    // 2) 统计计数
    auto readerStats = reader.statistics();
    check(readerStats.getBytesReceived() == payload.size(), "接收统计准确");
    check(writer.statistics().getBytesSent() == payload.size(), "发送统计准确");

    // 3) readExact / readUntil / writeLine
    (void)writer.flush();
    (void)reader.flush();
    (void)writer.write("LINE-ONE\nLINE-TWO\n");
    auto line1 = reader.readLine(64, csp::Duration(2000));
    check(line1.hasValue() && line1.value() == "LINE-ONE", "readLine 解析第一行",
          line1 ? line1.value() : line1.errorMessage());
    auto line2 = reader.readLine(64, csp::Duration(2000));
    check(line2.hasValue() && line2.value() == "LINE-TWO", "readLine 解析第二行",
          line2 ? line2.value() : line2.errorMessage());

    (void)writer.flush();
    (void)reader.flush();
    (void)writer.write("EXACT");
    auto exact = reader.readExact(5, csp::Duration(2000));
    check(exact.hasValue() && exact.value().size() == 5, "readExact 读满 5 字节",
          exact ? hexPreview(exact.value()) : exact.errorMessage());

    // 4) 二进制数据（含 0x00 与 0xFF，验证不是字符串截断）
    const csp::ByteBuffer binary = {0x00, 0x01, 0x7F, 0x80, 0xFE, 0xFF, 0x00};
    (void)writer.flush();
    (void)reader.flush();
    auto binaryWrite = writer.write(binary);
    check(binaryWrite.hasValue() && binaryWrite.value() == binary.size(), "写入二进制数据");
    auto binaryRead = readAtLeast(reader, binary.size(), csp::Duration(2000));
    check(binaryRead == binary, "二进制数据往返一致（含 0x00/0xFF）", hexPreview(binaryRead));

    // 5) waitForData 就绪检测
    (void)writer.flush();
    (void)reader.flush();
    (void)writer.write("WAIT");
    auto ready = reader.waitForData(csp::Duration(2000));
    check(ready.hasValue() && ready.value() >= 4, "waitForData 检测到数据",
          ready ? std::to_string(ready.value()) : ready.errorMessage());
    auto consumed = readAtLeast(reader, 4, csp::Duration(1000));
    check(consumed.size() == 4, "waitForData 未消费数据");

    // 6) 异步接收回调
    std::atomic<size_t> callbackBytes{0};
    std::atomic<int> callbackCount{0};
    std::string callbackData;
    std::mutex callbackMutex;

    reader.setDataCallback([&](const csp::Byte* data, size_t size) {
        {
            std::lock_guard<std::mutex> lock(callbackMutex);
            callbackData.append(reinterpret_cast<const char*>(data), size);
        }
        callbackBytes.fetch_add(size);
        callbackCount.fetch_add(1);
    });

    auto started = reader.startAsyncReceive();
    check(started.hasValue(), "启动异步接收", started.errorMessage());
    check(reader.isAsyncReceiving(), "isAsyncReceiving 为真");

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    (void)writer.flush();
    (void)reader.flush();
    (void)writer.write("ASYNC-PAYLOAD");

    const auto asyncDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    while (callbackBytes.load() < 13 && std::chrono::steady_clock::now() < asyncDeadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(callbackBytes.load() == 13, "异步回调收到全部字节",
          std::to_string(callbackBytes.load()));
    check(callbackCount.load() >= 1, "异步回调被触发");

    // 异步接收期间同步 read 应被明确拒绝，而不是抢数据
    auto conflict = reader.read(1, csp::Duration(10));
    check(conflict.error() == csp::ErrorCode::Busy, "异步接收期间同步 read 返回 Busy",
          conflict.errorMessage());

    reader.stopAsyncReceive();
    check(!reader.isAsyncReceiving(), "停止异步接收");

    // 7) 重启异步接收
    auto restarted = reader.startAsyncReceive();
    check(restarted.hasValue(), "重启异步接收", restarted.errorMessage());
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    (void)writer.write("AGAIN");
    const auto restartDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    while (callbackBytes.load() < 18 && std::chrono::steady_clock::now() < restartDeadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(callbackBytes.load() == 18, "重启后异步回调继续工作",
          std::to_string(callbackBytes.load()));
    reader.stopAsyncReceive();

    // 8) 回调内部停止接收（回归：曾会自 join 崩溃）
    std::atomic<bool> stopInsideCallback{false};
    reader.setDataCallback([&](const csp::Byte*, size_t) {
        stopInsideCallback.store(true);
        reader.stopAsyncReceive();
    });
    check(reader.startAsyncReceive().hasValue(), "再次启动异步接收");
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    (void)writer.write("STOP-INSIDE");
    const auto stopDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    while (!stopInsideCallback.load() && std::chrono::steady_clock::now() < stopDeadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(stopInsideCallback.load(), "回调内 stopAsyncReceive 未死锁");
    reader.stopAsyncReceive();

    // 9) 大块数据传输（验证部分写入重试）
    reader.setDataCallback(nullptr);
    (void)writer.flush();
    (void)reader.flush();
    csp::ByteBuffer big(4096);
    for (size_t i = 0; i < big.size(); ++i) {
        big[i] = static_cast<csp::Byte>(i & 0xFF);
    }
    auto bigWrite = writer.write(big, csp::Duration(3000));
    check(bigWrite.hasValue() && bigWrite.value() == big.size(),
          "写入 4096 字节", bigWrite ? std::to_string(bigWrite.value()) : bigWrite.errorMessage());
    auto bigRead = readAtLeast(reader, big.size(), csp::Duration(3000));
    check(bigRead.size() == big.size(), "读回 4096 字节",
          std::to_string(bigRead.size()));
    check(bigRead == big, "大块数据内容一致");

    writer.resetStatistics();
    check(writer.statistics().getBytesSent() == 0, "resetStatistics 清零发送计数");

    (void)writer.close();
    (void)reader.close();
}

void testErrorPaths(const std::string& name) {
    std::cout << "\n[4] 错误路径" << std::endl;
    csp::SerialPort port;
    auto opened = port.open(name, csp::SerialConfig::config_9600_8N1());
    if (!opened) {
        skip("打开端口用于错误路径测试", opened.errorMessage());
        return;
    }

    // 非法配置应在打开/设置时被拒绝
    csp::SerialConfig bad;
    bad.readBufferSize = 0;
    auto badResult = port.setConfig(bad);
    check(!badResult.hasValue() && badResult.error() == csp::ErrorCode::InvalidParameter,
          "setConfig 拒绝非法配置");

    // 重复打开
    auto again = port.open(name);
    check(!again.hasValue() && again.error() == csp::ErrorCode::AlreadyOpen,
          "重复打开返回 AlreadyOpen");

    // 不存在的端口
    csp::SerialPort missing;
    auto missingResult = missing.open("__NO_SUCH_PORT__");
    check(!missingResult.hasValue(), "打开不存在端口失败");
    check(!missingResult.errorMessage().empty(), "失败原因非空");

    // 写入 null
    auto nullWrite = port.write(nullptr, 8);
    check(!nullWrite.hasValue() && nullWrite.error() == csp::ErrorCode::InvalidParameter,
          "写入 nullptr 返回 InvalidParameter");

    // 零长度写入应成功且写入 0 字节
    auto zeroWrite = port.write(nullptr, 0);
    check(zeroWrite.hasValue() && zeroWrite.value() == 0, "零长度写入返回 0");

    (void)port.close();
    auto afterClose = port.read(1, csp::Duration(10));
    check(afterClose.error() == csp::ErrorCode::NotOpen, "关闭后读取返回 NotOpen");
}

} // namespace

int main(int argc, char* argv[]) {
    std::cout << "CSerialPort Loopback / Hardware Tests" << std::endl;
    std::cout << "Version: " << csp::SerialPort::version() << std::endl;
    std::cout << "=====================================" << std::endl;

    testEnumeration();

    std::string portA;
    std::string portB;
    if (argc >= 2) {
        portA = argv[1];
    }
    if (argc >= 3) {
        portB = argv[2];
    }

    if (portA.empty()) {
        // 优先挑选空闲端口：第二个端口默认保留给读端
        const auto ports = csp::SerialPort::enumerate(true);
        std::vector<std::string> available;
        for (const auto& info : ports) {
            if (info.isAvailable) {
                available.push_back(info.portName);
            }
        }
        if (available.size() >= 1) {
            portA = available[0];
        }
        if (available.size() >= 2) {
            portB = available[1];
        }
    }

    if (portA.empty()) {
        skip("实机测试", "系统未发现可用串口");
    } else {
        testSinglePort(portA);
        testErrorPaths(portA);
        if (!portB.empty()) {
            testLoopback(portA, portB);
        } else {
            skip("双端口回环", "需要两个可用串口");
        }
    }

    std::cout << "\n=====================================" << std::endl;
    std::cout << "Passed:  " << g_passed << std::endl;
    std::cout << "Failed:  " << g_failed << std::endl;
    std::cout << "Skipped: " << g_skipped << std::endl;
    return g_failed > 0 ? 1 : 0;
}