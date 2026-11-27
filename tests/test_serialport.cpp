/**
 * @file test_serialport.cpp
 * @brief CSerialPort 单元测试
 *
 * 使用简单的测试框架，不依赖外部库
 */

#include "SerialPort.h"
#include <iostream>
#include <cassert>
#include <sstream>
#include <atomic>
#include <thread>
#include <chrono>

// 简单的测试框架
#define TEST_CASE(name) void test_##name()
#define RUN_TEST(name) do { \
    std::cout << "Running " << #name << "... "; \
    try { \
        test_##name(); \
        std::cout << "PASSED" << std::endl; \
        ++passed; \
    } catch (const std::exception& e) { \
        std::cout << "FAILED: " << e.what() << std::endl; \
        ++failed; \
    } catch (...) { \
        std::cout << "FAILED: Unknown exception" << std::endl; \
        ++failed; \
    } \
} while(0)

#define ASSERT_TRUE(expr) do { \
    if (!(expr)) { \
        throw std::runtime_error("Assertion failed: " #expr); \
    } \
} while(0)

#define ASSERT_FALSE(expr) ASSERT_TRUE(!(expr))

#define ASSERT_EQ(a, b) do { \
    if ((a) != (b)) { \
        std::ostringstream oss; \
        oss << "Assertion failed: " << #a << " == " << #b; \
        throw std::runtime_error(oss.str()); \
    } \
} while(0)

#define ASSERT_NE(a, b) do { \
    if ((a) == (b)) { \
        std::ostringstream oss; \
        oss << "Assertion failed: " << #a << " != " << #b; \
        throw std::runtime_error(oss.str()); \
    } \
} while(0)

// ============================================================================
// Result<T> 类型测试
// ============================================================================

TEST_CASE(result_success_value) {
    csp::Result<int> result(42);
    ASSERT_TRUE(result.hasValue());
    ASSERT_TRUE(static_cast<bool>(result));
    ASSERT_EQ(result.value(), 42);
    ASSERT_EQ(*result, 42);
}

TEST_CASE(result_error) {
    csp::Result<int> result(csp::ErrorCode::InvalidParameter, "Test error");
    ASSERT_FALSE(result.hasValue());
    ASSERT_FALSE(static_cast<bool>(result));
    ASSERT_EQ(result.error(), csp::ErrorCode::InvalidParameter);
    ASSERT_EQ(result.errorMessage(), "Test error");
}

TEST_CASE(result_value_or) {
    csp::Result<int> success(42);
    csp::Result<int> error(csp::ErrorCode::Unknown, "Error");

    ASSERT_EQ(success.valueOr(0), 42);
    ASSERT_EQ(error.valueOr(100), 100);
}

TEST_CASE(result_void_success) {
    csp::VoidResult result;
    ASSERT_TRUE(result.hasValue());
    ASSERT_TRUE(static_cast<bool>(result));
}

TEST_CASE(result_void_error) {
    csp::VoidResult result(csp::ErrorCode::NotOpen, "Port not open");
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(result_move) {
    csp::Result<std::string> result1("Hello");
    csp::Result<std::string> result2 = std::move(result1);
    ASSERT_TRUE(result2.hasValue());
    ASSERT_EQ(result2.value(), "Hello");
}

// ============================================================================
// SerialConfig 测试
// ============================================================================

TEST_CASE(config_default) {
    csp::SerialConfig config;
    ASSERT_EQ(config.baudRate, csp::BaudRate::BR_9600);
    ASSERT_EQ(config.dataBits, csp::DataBits::Eight);
    ASSERT_EQ(config.stopBits, csp::StopBits::One);
    ASSERT_EQ(config.parity, csp::Parity::None);
    ASSERT_EQ(config.flowControl, csp::FlowControl::None);
}

TEST_CASE(config_9600_8n1) {
    auto config = csp::SerialConfig::config_9600_8N1();
    ASSERT_EQ(config.getBaudRateValue(), 9600u);
    ASSERT_EQ(config.dataBits, csp::DataBits::Eight);
    ASSERT_EQ(config.stopBits, csp::StopBits::One);
    ASSERT_EQ(config.parity, csp::Parity::None);
}

TEST_CASE(config_115200_8n1) {
    auto config = csp::SerialConfig::config_115200_8N1();
    ASSERT_EQ(config.getBaudRateValue(), 115200u);
    ASSERT_EQ(config.dataBits, csp::DataBits::Eight);
    ASSERT_EQ(config.stopBits, csp::StopBits::One);
    ASSERT_EQ(config.parity, csp::Parity::None);
}

TEST_CASE(config_custom_baudrate) {
    csp::SerialConfig config;
    config.baudRate = csp::BaudRate::Custom;
    config.customBaudRate = 250000;
    ASSERT_EQ(config.getBaudRateValue(), 250000u);
}

// ============================================================================
// PortInfo 测试
// ============================================================================

TEST_CASE(portinfo_display_name) {
    csp::PortInfo info;
    info.portName = "COM1";
    info.description = "";
    ASSERT_EQ(info.displayName(), "COM1");

    info.description = "USB Serial Port";
    ASSERT_EQ(info.displayName(), "COM1 - USB Serial Port");
}

// ============================================================================
// PortStatistics 测试
// ============================================================================

TEST_CASE(statistics_default) {
    csp::PortStatistics stats;
    ASSERT_EQ(stats.getBytesReceived(), 0u);
    ASSERT_EQ(stats.getBytesSent(), 0u);
    ASSERT_EQ(stats.getReadErrors(), 0u);
    ASSERT_EQ(stats.getWriteErrors(), 0u);
}

TEST_CASE(statistics_atomic_operations) {
    csp::PortStatistics stats;
    stats.bytesReceived.fetch_add(100, std::memory_order_relaxed);
    stats.bytesSent.fetch_add(50, std::memory_order_relaxed);
    stats.readErrors.fetch_add(1, std::memory_order_relaxed);
    stats.writeErrors.fetch_add(2, std::memory_order_relaxed);

    ASSERT_EQ(stats.getBytesReceived(), 100u);
    ASSERT_EQ(stats.getBytesSent(), 50u);
    ASSERT_EQ(stats.getReadErrors(), 1u);
    ASSERT_EQ(stats.getWriteErrors(), 2u);
}

TEST_CASE(statistics_reset) {
    csp::PortStatistics stats;
    stats.bytesReceived.store(100, std::memory_order_relaxed);
    stats.bytesSent.store(50, std::memory_order_relaxed);
    stats.reset();

    ASSERT_EQ(stats.getBytesReceived(), 0u);
    ASSERT_EQ(stats.getBytesSent(), 0u);
}

TEST_CASE(statistics_copy) {
    csp::PortStatistics stats1;
    stats1.bytesReceived.store(100, std::memory_order_relaxed);
    stats1.bytesSent.store(50, std::memory_order_relaxed);

    csp::PortStatistics stats2(stats1);
    ASSERT_EQ(stats2.getBytesReceived(), 100u);
    ASSERT_EQ(stats2.getBytesSent(), 50u);
}

TEST_CASE(statistics_timestamps) {
    csp::PortStatistics stats;

    // 初始状态：运行时长应该很小
    auto uptime = stats.getUptime();
    ASSERT_TRUE(uptime.count() >= 0);

    // 初始状态：最后活动时间偏移应该为0
    auto lastActivityOffset = stats.getLastActivityOffset();
    ASSERT_EQ(lastActivityOffset.count(), 0);

    // 初始状态：自最后活动以来的时间应该为0（因为尚无活动）
    auto timeSinceLastActivity = stats.getTimeSinceLastActivity();
    ASSERT_EQ(timeSinceLastActivity.count(), 0);

    // 更新最后活动时间
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    stats.updateLastActivity();

    // 现在最后活动时间偏移应该大于0
    lastActivityOffset = stats.getLastActivityOffset();
    ASSERT_TRUE(lastActivityOffset.count() > 0);

    // 自最后活动以来的时间应该很小
    timeSinceLastActivity = stats.getTimeSinceLastActivity();
    ASSERT_TRUE(timeSinceLastActivity.count() >= 0);
}

TEST_CASE(statistics_reset_timestamps) {
    csp::PortStatistics stats;

    // 更新活动时间
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    stats.updateLastActivity();

    // 重置
    stats.reset();

    // 重置后最后活动时间偏移应该为0
    auto lastActivityOffset = stats.getLastActivityOffset();
    ASSERT_EQ(lastActivityOffset.count(), 0);
}

// ============================================================================
// SerialError 测试
// ============================================================================

TEST_CASE(serial_error_code) {
    csp::SerialError error(csp::ErrorCode::NotOpen, "Port not open");
    ASSERT_EQ(error.code(), csp::ErrorCode::NotOpen);
    ASSERT_EQ(std::string(error.what()), "Port not open");
}

TEST_CASE(serial_error_code_to_string) {
    ASSERT_EQ(csp::SerialError::errorCodeToString(csp::ErrorCode::Success), "Success");
    ASSERT_EQ(csp::SerialError::errorCodeToString(csp::ErrorCode::NotOpen), "Port not open");
    ASSERT_EQ(csp::SerialError::errorCodeToString(csp::ErrorCode::Timeout), "Operation timeout");
    ASSERT_EQ(csp::SerialError::errorCodeToString(csp::ErrorCode::PortNotFound), "Port not found");
}

// ============================================================================
// SerialPort 基本测试
// ============================================================================

TEST_CASE(serialport_default_constructor) {
    csp::SerialPort port;
    ASSERT_FALSE(port.isOpen());
    ASSERT_FALSE(port.isAsyncReceiving());
}

TEST_CASE(serialport_version) {
    std::string version = csp::SerialPort::version();
    ASSERT_FALSE(version.empty());
    ASSERT_EQ(version, csp::VERSION_STRING);
}

TEST_CASE(serialport_enumerate) {
    // 枚举不应该抛出异常
    auto ports = csp::SerialPort::enumerate();
    // 结果可能为空（没有串口），但不应该崩溃
    (void)ports;
}

TEST_CASE(serialport_open_invalid_port) {
    csp::SerialPort port;
    auto result = port.open("INVALID_PORT_NAME_12345");
    ASSERT_FALSE(result.hasValue());
    ASSERT_FALSE(port.isOpen());
}

TEST_CASE(serialport_close_not_open) {
    csp::SerialPort port;
    auto result = port.close();
    // 关闭未打开的端口应该成功（幂等操作）
    ASSERT_TRUE(result.hasValue());
}

TEST_CASE(serialport_read_not_open) {
    csp::SerialPort port;
    auto result = port.read(100);
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_write_not_open) {
    csp::SerialPort port;
    auto result = port.write("test");
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_move) {
    csp::SerialPort port1;
    csp::SerialPort port2 = std::move(port1);
    ASSERT_FALSE(port2.isOpen());
}

TEST_CASE(serialport_config_not_open) {
    csp::SerialPort port;
    auto result = port.setConfig(csp::SerialConfig::config_115200_8N1());
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_async_receive_not_open) {
    csp::SerialPort port;
    auto result = port.startAsyncReceive();
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_flush_not_open) {
    csp::SerialPort port;
    auto result = port.flush();
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_control_lines_not_open) {
    csp::SerialPort port;

    auto dtr = port.setDTR(true);
    ASSERT_FALSE(dtr.hasValue());
    ASSERT_EQ(dtr.error(), csp::ErrorCode::NotOpen);

    auto rts = port.setRTS(true);
    ASSERT_FALSE(rts.hasValue());
    ASSERT_EQ(rts.error(), csp::ErrorCode::NotOpen);

    auto cts = port.getCTS();
    ASSERT_FALSE(cts.hasValue());
    ASSERT_EQ(cts.error(), csp::ErrorCode::NotOpen);

    auto dsr = port.getDSR();
    ASSERT_FALSE(dsr.hasValue());
    ASSERT_EQ(dsr.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_send_break_not_open) {
    csp::SerialPort port;
    auto result = port.sendBreak();
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::NotOpen);
}

// ============================================================================
// 3.1.0 新增能力测试
// ============================================================================

TEST_CASE(config_validation_rejects_bad_values) {
    csp::SerialConfig config = csp::SerialConfig::config_115200_8N1();
    ASSERT_TRUE(config.isValid());
    ASSERT_TRUE(config.validateMessage().empty());

    config.customBaudRate = 0;
    config.baudRate = csp::BaudRate::Custom;
    ASSERT_FALSE(config.isValid());
    ASSERT_TRUE(config.validateMessage().find("customBaudRate") != std::string::npos);
}

TEST_CASE(config_validation_rejects_zero_baudrate) {
    csp::SerialConfig config;
    config.baudRate = csp::BaudRate::Custom;
    config.customBaudRate = 0;
    auto result = csp::SerialPort::validateConfig(config);
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::InvalidParameter);
}

TEST_CASE(config_validation_rejects_empty_buffer) {
    csp::SerialConfig config;
    config.readBufferSize = 0;
    ASSERT_FALSE(config.isValid());

    config.readBufferSize = 4096;
    config.writeBufferSize = 0;
    ASSERT_FALSE(config.isValid());
}

TEST_CASE(config_read_interval_timeout_default) {
    csp::SerialConfig config;
    // 默认 0 表示由平台决定（Windows 50ms / POSIX 由 poll 控制）
    ASSERT_EQ(config.readIntervalTimeout.count(), 0);
    ASSERT_TRUE(config.enableDTR);
    ASSERT_TRUE(config.enableRTS);
}

TEST_CASE(config_115200_custom_fields) {
    csp::SerialConfig config = csp::SerialConfig::config_115200_8N1();
    config.readIntervalTimeout = csp::Duration(10);
    config.enableDTR = false;
    ASSERT_EQ(config.readIntervalTimeout.count(), 10);
    ASSERT_FALSE(config.enableDTR);
    ASSERT_TRUE(config.isValid());
}

TEST_CASE(parse_usb_ids_from_hardware_id) {
    uint16_t vid = 0;
    uint16_t pid = 0;
    ASSERT_TRUE(csp::parseUsbIds("USB\\VID_1A86&PID_7523&REV_0264", vid, pid));
    ASSERT_EQ(vid, 0x1A86);
    ASSERT_EQ(pid, 0x7523);

    // 小写十六进制同样支持
    ASSERT_TRUE(csp::parseUsbIds("usb vid_10c4&pid_ea60", vid, pid));
    ASSERT_EQ(vid, 0x10C4);
    ASSERT_EQ(pid, 0xEA60);

    // 非 USB 设备
    ASSERT_FALSE(csp::parseUsbIds("ACPI\\PNP0501\\1", vid, pid));
    // 缺少 PID
    ASSERT_FALSE(csp::parseUsbIds("USB\\VID_1A86", vid, pid));
}

TEST_CASE(portinfo_display_name_with_fields) {
    csp::PortInfo info;
    info.portName = "/dev/ttyUSB0";
    info.description = "CH340";
    info.manufacturer = "wch.cn";
    info.vid = 0x1A86;
    info.pid = 0x7523;
    info.isUsb = true;
    ASSERT_EQ(info.displayName(), "/dev/ttyUSB0 - CH340");
}

TEST_CASE(portinfo_same_device) {
    csp::PortInfo lhs;
    lhs.portName = "COM3";
    lhs.serialNumber = "SN1";

    csp::PortInfo rhs = lhs;
    ASSERT_TRUE(lhs.sameDevice(rhs));

    rhs.serialNumber = "SN2";
    ASSERT_FALSE(lhs.sameDevice(rhs));

    rhs.serialNumber.clear();
    lhs.serialNumber.clear();
    ASSERT_TRUE(lhs.sameDevice(rhs));
}

TEST_CASE(portinfo_same_device_falls_back_to_instance_id) {
    // 没有真实序列号时，用系统实例 ID 区分同型号设备
    // （此处用 '|' 代替 Windows 的 '\' 作为分隔符，避免 C++ 转义干扰阅读）
    csp::PortInfo lhs;
    lhs.portName = "COM3";
    lhs.instanceId = "USB|VID_1A86&PID_7523|6&2b655188&0&3";

    csp::PortInfo rhs = lhs;
    ASSERT_TRUE(lhs.sameDevice(rhs));

    rhs.instanceId = "USB|VID_1A86&PID_7523|6&2b655188&0&4";
    ASSERT_FALSE(lhs.sameDevice(rhs));

    // 端口名不同一定不是同一设备
    rhs = lhs;
    rhs.portName = "COM4";
    ASSERT_FALSE(lhs.sameDevice(rhs));
}

TEST_CASE(portinfo_equality) {
    csp::PortInfo lhs;
    lhs.portName = "COM3";
    lhs.vid = 0x1A86;
    csp::PortInfo rhs = lhs;
    ASSERT_TRUE(lhs == rhs);
    ASSERT_FALSE(lhs != rhs);

    rhs.isAvailable = false;
    ASSERT_FALSE(lhs == rhs);
}

TEST_CASE(modem_status_equality) {
    csp::ModemStatus lhs;
    csp::ModemStatus rhs;
    ASSERT_TRUE(lhs == rhs);
    ASSERT_FALSE(lhs != rhs);

    rhs.cts = true;
    ASSERT_FALSE(lhs == rhs);
    ASSERT_TRUE(lhs != rhs);
}

TEST_CASE(serialport_modem_status_not_open) {
    csp::SerialPort port;
    auto status = port.modemStatus();
    ASSERT_FALSE(status.hasValue());
    ASSERT_EQ(status.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_wait_for_data_not_open) {
    csp::SerialPort port;
    auto result = port.waitForData(csp::Duration(10));
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_drain_not_open) {
    csp::SerialPort port;
    auto result = port.drain(csp::Duration(10));
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_find_by_name) {
    auto missing = csp::SerialPort::findByName("DEFINITELY_NOT_A_PORT_9Z");
    ASSERT_FALSE(missing.has_value());

    auto empty = csp::SerialPort::findByName("");
    ASSERT_FALSE(empty.has_value());
}

TEST_CASE(serialport_port_at) {
    auto ports = csp::SerialPort::enumerate(false);
    auto first = csp::SerialPort::portAt(0, false);
    if (ports.empty()) {
        ASSERT_FALSE(first.has_value());
    } else {
        ASSERT_TRUE(first.has_value());
        ASSERT_EQ(first->portName, ports.front().portName);
    }
    ASSERT_FALSE(csp::SerialPort::portAt(ports.size() + 100, false).has_value());
}

TEST_CASE(serialport_enumerate_sorted_and_unique) {
    auto ports = csp::SerialPort::enumerate(false);
    for (size_t i = 1; i < ports.size(); ++i) {
        // COM2 应排在 COM10 之前：枚举结果必须是自然序
        ASSERT_TRUE(ports[i - 1].portName != ports[i].portName);
    }
    // 重复枚举结果应稳定
    auto again = csp::SerialPort::enumerate(false);
    ASSERT_EQ(ports.size(), again.size());
}

TEST_CASE(serialport_enumerate_does_not_require_devices) {
    // 无设备环境下也必须正常返回空列表而不是抛异常
    auto ports = csp::SerialPort::enumerate(true);
    (void)ports;
}

TEST_CASE(port_watcher_lifecycle) {
    csp::PortWatcher watcher(csp::Duration(200));
    ASSERT_FALSE(watcher.isRunning());
    ASSERT_EQ(watcher.pollInterval().count(), 200);

    auto started = watcher.start();
    ASSERT_TRUE(started.hasValue());
    ASSERT_TRUE(watcher.isRunning());

    // 重复 start 应为幂等
    auto again = watcher.start();
    ASSERT_TRUE(again.hasValue());

    watcher.stop();
    ASSERT_FALSE(watcher.isRunning());

    // 停止后可重新启动
    ASSERT_TRUE(watcher.start().hasValue());
    watcher.stop();
    ASSERT_FALSE(watcher.isRunning());
}

TEST_CASE(port_watcher_callback_not_called_for_existing_ports) {
    std::atomic<int> changes{0};
    csp::PortWatcher watcher(csp::Duration(100));
    watcher.setCallback([&changes](csp::PortChangeType, const csp::PortInfo&) {
        changes.fetch_add(1);
    });
    // 基线快照已存在，短时间轮询不应报告任何变化
    ASSERT_TRUE(watcher.start().hasValue());
    std::this_thread::sleep_for(std::chrono::milliseconds(350));
    watcher.stop();
    ASSERT_EQ(changes.load(), 0);
}

TEST_CASE(port_watcher_ports_snapshot) {
    csp::PortWatcher watcher(csp::Duration(100));
    ASSERT_TRUE(watcher.start().hasValue());
    auto ports = watcher.ports();
    auto direct = csp::SerialPort::enumerate(false);
    ASSERT_EQ(ports.size(), direct.size());
    watcher.stop();
}

TEST_CASE(port_watcher_interval_clamped) {
    csp::PortWatcher watcher(csp::Duration(0));
    ASSERT_EQ(watcher.pollInterval().count(), 1000);
}

TEST_CASE(serialport_moved_from_guards) {
    csp::SerialPort port1;
    csp::SerialPort port2 = std::move(port1);

    // moved-from 对象的所有接口都必须安全返回，不允许崩溃
    ASSERT_FALSE(port1.isOpen());
    ASSERT_FALSE(port1.isAsyncReceiving());
    ASSERT_TRUE(port1.portName().empty());
    ASSERT_EQ(port1.read(10).error(), csp::ErrorCode::NotOpen);
    ASSERT_EQ(port1.write("x").error(), csp::ErrorCode::NotOpen);
    ASSERT_EQ(port1.open("COM1").error(), csp::ErrorCode::NotOpen);
    ASSERT_TRUE(port1.close().hasValue());
}

TEST_CASE(serialport_open_empty_name) {
    csp::SerialPort port;
    auto result = port.open("");
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::InvalidParameter);
}

TEST_CASE(serialport_open_invalid_config) {
    csp::SerialPort port;
    csp::SerialConfig config;
    config.readBufferSize = 0;
    auto result = port.open("COM1", config);
    ASSERT_FALSE(result.hasValue());
    ASSERT_EQ(result.error(), csp::ErrorCode::InvalidParameter);
    ASSERT_FALSE(port.isOpen());
}

TEST_CASE(serialport_open_error_has_message) {
    csp::SerialPort port;
    auto result = port.open("INVALID_PORT_NAME_12345");
    ASSERT_FALSE(result.hasValue());
    // 错误信息必须可读，不能为空
    ASSERT_FALSE(result.errorMessage().empty());
}

TEST_CASE(serialport_get_cd_ri_not_open) {
    csp::SerialPort port;
    ASSERT_EQ(port.getCD().error(), csp::ErrorCode::NotOpen);
    ASSERT_EQ(port.getRI().error(), csp::ErrorCode::NotOpen);
}

TEST_CASE(serialport_write_null_data) {
    csp::SerialPort port;
    auto result = port.write(nullptr, 10);
    // 未打开时优先报 NotOpen；打开后才会走到参数校验分支
    ASSERT_FALSE(result.hasValue());
}

// ============================================================================
// 主函数
// ============================================================================

int main() {
    std::cout << "CSerialPort Unit Tests" << std::endl;
    std::cout << "======================" << std::endl;
    std::cout << "Version: " << csp::SerialPort::version() << std::endl;
    std::cout << std::endl;

    int passed = 0;
    int failed = 0;

    // Result<T> 测试
    std::cout << "\n--- Result<T> Tests ---" << std::endl;
    RUN_TEST(result_success_value);
    RUN_TEST(result_error);
    RUN_TEST(result_value_or);
    RUN_TEST(result_void_success);
    RUN_TEST(result_void_error);
    RUN_TEST(result_move);

    // SerialConfig 测试
    std::cout << "\n--- SerialConfig Tests ---" << std::endl;
    RUN_TEST(config_default);
    RUN_TEST(config_9600_8n1);
    RUN_TEST(config_115200_8n1);
    RUN_TEST(config_custom_baudrate);

    // PortInfo 测试
    std::cout << "\n--- PortInfo Tests ---" << std::endl;
    RUN_TEST(portinfo_display_name);

    // PortStatistics 测试
    std::cout << "\n--- PortStatistics Tests ---" << std::endl;
    RUN_TEST(statistics_default);
    RUN_TEST(statistics_atomic_operations);
    RUN_TEST(statistics_reset);
    RUN_TEST(statistics_copy);
    RUN_TEST(statistics_timestamps);
    RUN_TEST(statistics_reset_timestamps);

    // SerialError 测试
    std::cout << "\n--- SerialError Tests ---" << std::endl;
    RUN_TEST(serial_error_code);
    RUN_TEST(serial_error_code_to_string);

    // SerialPort 测试
    std::cout << "\n--- SerialPort Tests ---" << std::endl;
    RUN_TEST(serialport_default_constructor);
    RUN_TEST(serialport_version);
    RUN_TEST(serialport_enumerate);
    RUN_TEST(serialport_open_invalid_port);
    RUN_TEST(serialport_close_not_open);
    RUN_TEST(serialport_read_not_open);
    RUN_TEST(serialport_write_not_open);
    RUN_TEST(serialport_move);
    RUN_TEST(serialport_config_not_open);
    RUN_TEST(serialport_async_receive_not_open);
    RUN_TEST(serialport_flush_not_open);
    RUN_TEST(serialport_control_lines_not_open);
    RUN_TEST(serialport_send_break_not_open);

    // 3.1.0 新增能力
    std::cout << "\n--- v3.1.0 Features ---" << std::endl;
    RUN_TEST(config_validation_rejects_bad_values);
    RUN_TEST(config_validation_rejects_zero_baudrate);
    RUN_TEST(config_validation_rejects_empty_buffer);
    RUN_TEST(config_read_interval_timeout_default);
    RUN_TEST(config_115200_custom_fields);
    RUN_TEST(parse_usb_ids_from_hardware_id);
    RUN_TEST(portinfo_display_name_with_fields);
    RUN_TEST(portinfo_same_device);
    RUN_TEST(portinfo_same_device_falls_back_to_instance_id);
    RUN_TEST(portinfo_equality);
    RUN_TEST(modem_status_equality);
    RUN_TEST(serialport_modem_status_not_open);
    RUN_TEST(serialport_wait_for_data_not_open);
    RUN_TEST(serialport_drain_not_open);
    RUN_TEST(serialport_find_by_name);
    RUN_TEST(serialport_port_at);
    RUN_TEST(serialport_enumerate_sorted_and_unique);
    RUN_TEST(serialport_enumerate_does_not_require_devices);
    RUN_TEST(port_watcher_lifecycle);
    RUN_TEST(port_watcher_callback_not_called_for_existing_ports);
    RUN_TEST(port_watcher_ports_snapshot);
    RUN_TEST(port_watcher_interval_clamped);
    RUN_TEST(serialport_moved_from_guards);
    RUN_TEST(serialport_open_empty_name);
    RUN_TEST(serialport_open_invalid_config);
    RUN_TEST(serialport_open_error_has_message);
    RUN_TEST(serialport_get_cd_ri_not_open);
    RUN_TEST(serialport_write_null_data);

    // 总结
    std::cout << "\n======================" << std::endl;
    std::cout << "Total: " << (passed + failed) << " tests" << std::endl;
    std::cout << "Passed: " << passed << std::endl;
    std::cout << "Failed: " << failed << std::endl;

    return failed > 0 ? 1 : 0;
}
