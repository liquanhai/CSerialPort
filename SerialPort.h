/**
 * @file SerialPort.h
 * @brief 现代C++跨平台串口通信库
 * @author CSerialPort Team
 * @version 3.1.0
 * @date 2026-01-01
 * 
 * @details
 * 本库使用现代C++17特性重写，支持Windows和Linux双平台。
 * 
 * 主要特性：
 * - 跨平台支持（Windows/Linux）
 * - RAII资源管理
 * - 线程安全设计
 * - 异步I/O操作
 * - 回调机制
 * - 智能指针管理
 * 
 * @copyright MIT License
 */

#ifndef CSERIAL_PORT_H
#define CSERIAL_PORT_H

// ============================================================================
// 平台检测
// ============================================================================
#if defined(_WIN32) || defined(_WIN64)
    #define CSERIALPORT_PLATFORM_WINDOWS 1
    #define CSERIALPORT_PLATFORM_LINUX 0
    #define CSERIALPORT_PLATFORM_MACOS 0
#elif defined(__APPLE__)
    #define CSERIALPORT_PLATFORM_WINDOWS 0
    #define CSERIALPORT_PLATFORM_LINUX 0
    #define CSERIALPORT_PLATFORM_MACOS 1
#elif defined(__linux__) || defined(__unix__)
    #define CSERIALPORT_PLATFORM_WINDOWS 0
    #define CSERIALPORT_PLATFORM_LINUX 1
    #define CSERIALPORT_PLATFORM_MACOS 0
#else
    #error "Unsupported platform"
#endif

//! 任意 POSIX 系统（Linux / macOS / BSD），共享 termios 实现路径
#define CSERIALPORT_PLATFORM_POSIX (CSERIALPORT_PLATFORM_LINUX || CSERIALPORT_PLATFORM_MACOS)

// ============================================================================
// DLL 导出宏
// ============================================================================
#if CSERIALPORT_PLATFORM_WINDOWS
    #if defined(CSERIALPORT_STATIC)
        #define CSERIALPORT_API
    #elif defined(CSERIALPORT_EXPORTS)
        #define CSERIALPORT_API __declspec(dllexport)
    #else
        #define CSERIALPORT_API __declspec(dllimport)
    #endif
#else
    #define CSERIALPORT_API
#endif

// ============================================================================
// 标准库头文件
// ============================================================================
#include <string>
#include <vector>
#include <memory>
#include <functional>
#include <optional>
#include <chrono>
#include <thread>
#include <mutex>
#include <atomic>
#include <future>
#include <cstdint>
#include <stdexcept>
#include <cctype>

// ============================================================================
// 平台特定头文件
// ============================================================================
#if CSERIALPORT_PLATFORM_WINDOWS
    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #include <windows.h>
#elif CSERIALPORT_PLATFORM_LINUX
    #include <termios.h>
    #include <unistd.h>
    #include <fcntl.h>
    #include <sys/ioctl.h>
    #include <sys/select.h>
    #include <errno.h>
    #include <dirent.h>
#endif

namespace csp {

// ============================================================================
// 版本信息
// ============================================================================
constexpr int VERSION_MAJOR = 3;
constexpr int VERSION_MINOR = 1;
constexpr int VERSION_PATCH = 0;
constexpr const char* VERSION_STRING = "3.1.0";

// ============================================================================
// 枚举类型定义
// ============================================================================

/**
 * @brief 波特率枚举
 */
enum class BaudRate : uint32_t {
    BR_110    = 110,
    BR_300    = 300,
    BR_600    = 600,
    BR_1200   = 1200,
    BR_2400   = 2400,
    BR_4800   = 4800,
    BR_9600   = 9600,
    BR_14400  = 14400,
    BR_19200  = 19200,
    BR_38400  = 38400,
    BR_57600  = 57600,
    BR_115200 = 115200,
    BR_230400 = 230400,
    BR_460800 = 460800,
    BR_921600 = 921600,
    Custom    = 0
};

/**
 * @brief 数据位枚举
 */
enum class DataBits : uint8_t {
    Five  = 5,
    Six   = 6,
    Seven = 7,
    Eight = 8
};

/**
 * @brief 停止位枚举
 */
enum class StopBits : uint8_t {
    One     = 1,
    OneHalf = 2,
    Two     = 3
};

/**
 * @brief 校验位枚举
 */
enum class Parity : uint8_t {
    None  = 0,
    Odd   = 1,
    Even  = 2,
    Mark  = 3,
    Space = 4
};

/**
 * @brief 流控制枚举
 */
enum class FlowControl : uint8_t {
    None     = 0,
    Hardware = 1,
    Software = 2
};

/**
 * @brief 错误码枚举
 */
enum class ErrorCode : int {
    Success = 0,
    Unknown = 1,
    InvalidParameter = 2,
    NotOpen = 3,
    AlreadyOpen = 4,
    Timeout = 5,
    OpenFailed = 100,
    CloseFailed = 101,
    PortNotFound = 102,
    PermissionDenied = 103,
    PortBusy = 104,
    ConfigFailed = 200,
    ReadFailed = 300,
    WriteFailed = 301,
    BufferOverflow = 302,
    Busy = 400,           ///< 资源被另一模式占用（如异步接收期间调用同步 read）
    Unsupported = 500     ///< 当前平台不支持该功能
};

/**
 * @brief 串口事件类型
 */
enum class EventType : uint8_t {
    DataReceived = 1,
    DataSent = 2,
    Error = 3,
    BreakDetected = 4,
    CtsChanged = 5,
    DsrChanged = 6
};

// ============================================================================
// 类型别名
// ============================================================================
using Byte = uint8_t;
using ByteBuffer = std::vector<Byte>;
using Duration = std::chrono::milliseconds;
using DataCallback = std::function<void(const Byte* data, size_t size)>;
using EventCallback = std::function<void(EventType event)>;
using ErrorCallback = std::function<void(ErrorCode error, const std::string& message)>;

/**
 * @brief 调制解调器控制线状态（一次系统调用读取全部控制线）
 */
struct ModemStatus {
    bool cts = false;  ///< Clear To Send
    bool dsr = false;  ///< Data Set Ready
    bool cd  = false;  ///< Carrier Detect
    bool ri  = false;  ///< Ring Indicator

    bool operator==(const ModemStatus& other) const noexcept {
        return cts == other.cts && dsr == other.dsr && cd == other.cd && ri == other.ri;
    }
    bool operator!=(const ModemStatus& other) const noexcept { return !(*this == other); }
};

// ============================================================================
// 结构体定义
// ============================================================================

/**
 * @brief 串口配置结构体
 */
struct SerialConfig {
    BaudRate baudRate = BaudRate::BR_9600;
    DataBits dataBits = DataBits::Eight;
    StopBits stopBits = StopBits::One;
    Parity parity = Parity::None;
    FlowControl flowControl = FlowControl::None;
    uint32_t customBaudRate = 0;
    Duration readTimeout = Duration(1000);
    Duration writeTimeout = Duration(1000);
    size_t readBufferSize = 4096;
    size_t writeBufferSize = 4096;

    /// 字符间超时（帧间隔）。0 表示使用平台默认值：
    /// Windows 为 50ms，POSIX 为 VTIME=1（100ms）。
    /// 该值影响 read() 返回的及时性：串口空闲超过此间隔后，read() 立即返回已收到的数据。
    Duration readIntervalTimeout = Duration(0);

    /// 打开串口后立即置位 DTR（部分 USB 转串口设备依赖 DTR 才能正常收发）
    bool enableDTR = true;

    /// 打开串口后立即置位 RTS（启用硬件流控时由驱动接管，此设置不生效）
    bool enableRTS = true;

    uint32_t getBaudRateValue() const noexcept {
        return (baudRate == BaudRate::Custom) ? customBaudRate : static_cast<uint32_t>(baudRate);
    }

    /// 参数合法性校验，返回空字符串表示合法，否则返回错误描述。
    /// 该检查不依赖已打开的设备，可在打开前调用。
    std::string validateMessage() const {
        if (baudRate == BaudRate::Custom && customBaudRate == 0) {
            return "BaudRate::Custom requires a non-zero customBaudRate";
        }
        const uint32_t baud = getBaudRateValue();
        if (baud == 0) {
            return "Baud rate must be greater than 0";
        }
        if (baud > 40000000u) {
            return "Baud rate is unreasonably large: " + std::to_string(baud);
        }
        if (static_cast<uint8_t>(dataBits) < 5 || static_cast<uint8_t>(dataBits) > 8) {
            return "Data bits must be 5, 6, 7 or 8";
        }
        if (stopBits != StopBits::One && stopBits != StopBits::OneHalf &&
            stopBits != StopBits::Two) {
            return "Invalid stop bits";
        }
        if (static_cast<uint8_t>(parity) > static_cast<uint8_t>(Parity::Space)) {
            return "Invalid parity";
        }
        if (static_cast<uint8_t>(flowControl) > static_cast<uint8_t>(FlowControl::Software)) {
            return "Invalid flow control";
        }
        if (readTimeout.count() < 0 || writeTimeout.count() < 0 ||
            readIntervalTimeout.count() < 0) {
            return "Timeout must not be negative";
        }
        if (readBufferSize == 0 || writeBufferSize == 0) {
            return "Buffer size must be greater than 0";
        }
        if (readBufferSize > 64u * 1024u * 1024u || writeBufferSize > 64u * 1024u * 1024u) {
            return "Buffer size is unreasonably large";
        }
        return {};
    }

    bool isValid() const { return validateMessage().empty(); }

    static SerialConfig defaultConfig() noexcept { return SerialConfig{}; }
    
    static SerialConfig config_9600_8N1() noexcept {
        SerialConfig cfg;
        cfg.baudRate = BaudRate::BR_9600;
        cfg.dataBits = DataBits::Eight;
        cfg.stopBits = StopBits::One;
        cfg.parity = Parity::None;
        return cfg;
    }
    
    static SerialConfig config_115200_8N1() noexcept {
        SerialConfig cfg;
        cfg.baudRate = BaudRate::BR_115200;
        cfg.dataBits = DataBits::Eight;
        cfg.stopBits = StopBits::One;
        cfg.parity = Parity::None;
        return cfg;
    }
};

/**
 * @brief 串口信息结构体
 *
 * 相比仅提供端口名，这里尽量填充设备描述、厂商、序列号与 USB VID/PID，
 * 便于上层做设备识别（例如自动连接指定型号的 USB 转串口设备）。
 * 平台能提供多少信息就填多少，无法获取的字段为空或 0。
 */
struct PortInfo {
    std::string portName;       ///< 端口名，如 "COM3" 或 "/dev/ttyUSB0"
    std::string description;    ///< 设备友好名称
    std::string hardwareId;     ///< 硬件 ID / 设备路径
    std::string manufacturer;   ///< 厂商名称
    std::string serialNumber;   ///< 设备序列号（仅当设备真实上报时非空）
    std::string instanceId;     ///< 系统实例 ID，用于区分同型号的多个设备
    uint16_t vid = 0;           ///< USB Vendor ID，0 表示未知或非 USB 设备
    uint16_t pid = 0;           ///< USB Product ID，0 表示未知或非 USB 设备
    bool isUsb = false;         ///< 是否为 USB 串口设备
    bool isAvailable = true;    ///< 当前是否可打开（未被占用且存在）

    std::string displayName() const {
        return description.empty() ? portName : portName + " - " + description;
    }

    /// 判断两个 PortInfo 是否描述同一个物理设备（忽略可用状态）。
    /// 优先用序列号；没有序列号则退化为实例 ID，最后才用端口名。
    bool sameDevice(const PortInfo& other) const noexcept {
        if (!serialNumber.empty() && !other.serialNumber.empty()) {
            return portName == other.portName && serialNumber == other.serialNumber;
        }
        if (!instanceId.empty() && !other.instanceId.empty()) {
            return portName == other.portName && instanceId == other.instanceId;
        }
        return portName == other.portName;
    }

    bool operator==(const PortInfo& other) const noexcept {
        return portName == other.portName &&
               description == other.description &&
               hardwareId == other.hardwareId &&
               manufacturer == other.manufacturer &&
               serialNumber == other.serialNumber &&
               instanceId == other.instanceId &&
               vid == other.vid && pid == other.pid &&
               isUsb == other.isUsb && isAvailable == other.isAvailable;
    }
    bool operator!=(const PortInfo& other) const noexcept { return !(*this == other); }
};

/// 从硬件 ID 字符串（如 "USB\\VID_1A86&PID_7523"）解析 USB VID/PID
inline bool parseUsbIds(const std::string& hardwareId, uint16_t& vid, uint16_t& pid) {
    auto hex4 = [](const std::string& s, size_t pos, uint16_t& out) {
        if (pos + 4 > s.size()) return false;
        uint16_t value = 0;
        for (size_t i = pos; i < pos + 4; ++i) {
            const char c = s[i];
            int digit;
            if (c >= '0' && c <= '9') digit = c - '0';
            else if (c >= 'a' && c <= 'f') digit = c - 'a' + 10;
            else if (c >= 'A' && c <= 'F') digit = c - 'A' + 10;
            else return false;
            value = static_cast<uint16_t>(value * 16 + digit);
        }
        out = value;
        return true;
    };

    // 硬件 ID 的大小写随驱动而异（"USB\VID_1A86" 与 "usb vid_10c4"），统一转大写后再查找
    std::string upper;
    upper.reserve(hardwareId.size());
    for (char c : hardwareId) {
        upper.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }

    const size_t vidPos = upper.find("VID_");
    const size_t pidPos = upper.find("PID_");
    if (vidPos == std::string::npos || pidPos == std::string::npos) {
        return false;
    }
    uint16_t parsedVid = 0;
    uint16_t parsedPid = 0;
    if (!hex4(upper, vidPos + 4, parsedVid) || !hex4(upper, pidPos + 4, parsedPid)) {
        return false;
    }
    vid = parsedVid;
    pid = parsedPid;
    return true;
}

/**
 * @brief 串口统计信息（线程安全）
 */
struct PortStatistics {
    std::atomic<uint64_t> bytesReceived{0};
    std::atomic<uint64_t> bytesSent{0};
    std::atomic<uint64_t> readErrors{0};
    std::atomic<uint64_t> writeErrors{0};

    // 使用原子纳秒偏移量存储开始时间，避免数据竞争
    std::atomic<int64_t> startTimeNs{0};
    std::atomic<int64_t> lastActivityTime{0};

    PortStatistics()
        : startTimeNs(std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch()).count())
        , lastActivityTime(0) {}

    PortStatistics(const PortStatistics& other) noexcept
        : bytesReceived(other.bytesReceived.load(std::memory_order_relaxed))
        , bytesSent(other.bytesSent.load(std::memory_order_relaxed))
        , readErrors(other.readErrors.load(std::memory_order_relaxed))
        , writeErrors(other.writeErrors.load(std::memory_order_relaxed))
        , startTimeNs(other.startTimeNs.load(std::memory_order_relaxed))
        , lastActivityTime(other.lastActivityTime.load(std::memory_order_relaxed)) {}

    PortStatistics& operator=(const PortStatistics& other) noexcept {
        if (this != &other) {
            bytesReceived.store(other.bytesReceived.load(std::memory_order_relaxed), std::memory_order_relaxed);
            bytesSent.store(other.bytesSent.load(std::memory_order_relaxed), std::memory_order_relaxed);
            readErrors.store(other.readErrors.load(std::memory_order_relaxed), std::memory_order_relaxed);
            writeErrors.store(other.writeErrors.load(std::memory_order_relaxed), std::memory_order_relaxed);
            startTimeNs.store(other.startTimeNs.load(std::memory_order_relaxed), std::memory_order_relaxed);
            lastActivityTime.store(other.lastActivityTime.load(std::memory_order_relaxed), std::memory_order_relaxed);
        }
        return *this;
    }

    void reset() noexcept {
        bytesReceived.store(0, std::memory_order_relaxed);
        bytesSent.store(0, std::memory_order_relaxed);
        readErrors.store(0, std::memory_order_relaxed);
        writeErrors.store(0, std::memory_order_relaxed);
        startTimeNs.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count(), std::memory_order_relaxed);
        lastActivityTime.store(0, std::memory_order_relaxed);
    }

    void updateLastActivity() noexcept {
        auto nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        auto start = startTimeNs.load(std::memory_order_relaxed);
        lastActivityTime.store(nowNs - start, std::memory_order_relaxed);
    }

    uint64_t getBytesReceived() const noexcept { return bytesReceived.load(std::memory_order_relaxed); }
    uint64_t getBytesSent() const noexcept { return bytesSent.load(std::memory_order_relaxed); }
    uint64_t getReadErrors() const noexcept { return readErrors.load(std::memory_order_relaxed); }
    uint64_t getWriteErrors() const noexcept { return writeErrors.load(std::memory_order_relaxed); }

    Duration getUptime() const noexcept {
        auto nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        auto start = startTimeNs.load(std::memory_order_relaxed);
        return std::chrono::duration_cast<Duration>(std::chrono::nanoseconds(nowNs - start));
    }

    Duration getLastActivityOffset() const noexcept {
        return Duration(std::chrono::duration_cast<Duration>(
            std::chrono::nanoseconds(lastActivityTime.load(std::memory_order_relaxed))));
    }

    Duration getTimeSinceLastActivity() const noexcept {
        auto offset = lastActivityTime.load(std::memory_order_relaxed);
        if (offset == 0) {
            return Duration(0);
        }
        auto start = startTimeNs.load(std::memory_order_relaxed);
        auto lastActivityNs = start + offset;
        auto nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        return std::chrono::duration_cast<Duration>(std::chrono::nanoseconds(nowNs - lastActivityNs));
    }
};

// ============================================================================
// 错误处理类
// ============================================================================

/**
 * @brief 串口错误类
 */
class CSERIALPORT_API SerialError : public std::runtime_error {
public:
    explicit SerialError(ErrorCode code, const std::string& message = "")
        : std::runtime_error(message.empty() ? errorCodeToString(code) : message)
        , code_(code) {}
    
    ErrorCode code() const noexcept { return code_; }
    
    static std::string errorCodeToString(ErrorCode code) {
        switch (code) {
            case ErrorCode::Success: return "Success";
            case ErrorCode::Unknown: return "Unknown error";
            case ErrorCode::InvalidParameter: return "Invalid parameter";
            case ErrorCode::NotOpen: return "Port not open";
            case ErrorCode::AlreadyOpen: return "Port already open";
            case ErrorCode::Timeout: return "Operation timeout";
            case ErrorCode::OpenFailed: return "Failed to open port";
            case ErrorCode::CloseFailed: return "Failed to close port";
            case ErrorCode::PortNotFound: return "Port not found";
            case ErrorCode::PermissionDenied: return "Permission denied";
            case ErrorCode::PortBusy: return "Port is busy";
            case ErrorCode::ConfigFailed: return "Configuration failed";
            case ErrorCode::ReadFailed: return "Read failed";
            case ErrorCode::WriteFailed: return "Write failed";
            case ErrorCode::BufferOverflow: return "Buffer overflow";
            case ErrorCode::Busy: return "Resource is busy";
            case ErrorCode::Unsupported: return "Operation not supported on this platform";
            default: return "Unknown error code";
        }
    }

private:
    ErrorCode code_;
};

// ============================================================================
// 结果类型
// ============================================================================

/**
 * @brief 操作结果类型
 */
template<typename T>
class CSERIALPORT_API Result {
public:
    Result(const T& value) : value_(value), hasValue_(true) {}
    Result(T&& value) : value_(std::move(value)), hasValue_(true) {}
    Result(ErrorCode code, const std::string& msg = "")
        : error_(code), errorMsg_(msg), hasValue_(false) {}

    // 拷贝构造函数
    Result(const Result& other)
        : value_(other.value_), error_(other.error_), errorMsg_(other.errorMsg_), hasValue_(other.hasValue_) {}

    // 移动构造函数
    Result(Result&& other) noexcept
        : value_(std::move(other.value_)), error_(other.error_), errorMsg_(std::move(other.errorMsg_)), hasValue_(other.hasValue_) {}

    // 拷贝赋值运算符
    Result& operator=(const Result& other) {
        if (this != &other) {
            value_ = other.value_;
            error_ = other.error_;
            errorMsg_ = other.errorMsg_;
            hasValue_ = other.hasValue_;
        }
        return *this;
    }

    // 移动赋值运算符
    Result& operator=(Result&& other) noexcept {
        if (this != &other) {
            value_ = std::move(other.value_);
            error_ = other.error_;
            errorMsg_ = std::move(other.errorMsg_);
            hasValue_ = other.hasValue_;
        }
        return *this;
    }

    bool hasValue() const noexcept { return hasValue_; }
    explicit operator bool() const noexcept { return hasValue_; }

    T& value() & {
        if (!hasValue_) throw SerialError(error_, errorMsg_);
        return value_;
    }
    const T& value() const& {
        if (!hasValue_) throw SerialError(error_, errorMsg_);
        return value_;
    }
    T&& value() && {
        if (!hasValue_) throw SerialError(error_, errorMsg_);
        return std::move(value_);
    }

    template<typename U>
    T valueOr(U&& defaultValue) const& {
        return hasValue_ ? value_ : static_cast<T>(std::forward<U>(defaultValue));
    }

    ErrorCode error() const noexcept { return error_; }
    const std::string& errorMessage() const noexcept { return errorMsg_; }

    T& operator*() & { return value(); }
    const T& operator*() const& { return value(); }
    T* operator->() { return &value(); }
    const T* operator->() const { return &value(); }

private:
    T value_{};
    ErrorCode error_ = ErrorCode::Success;
    std::string errorMsg_;
    bool hasValue_;
};

/**
 * @brief 无返回值的操作结果特化
 */
template<>
class CSERIALPORT_API Result<void> {
public:
    Result() : hasValue_(true) {}
    Result(ErrorCode code, const std::string& msg = "")
        : error_(code), errorMsg_(msg), hasValue_(false) {}

    // 拷贝构造函数
    Result(const Result& other)
        : error_(other.error_), errorMsg_(other.errorMsg_), hasValue_(other.hasValue_) {}

    // 移动构造函数
    Result(Result&& other) noexcept
        : error_(other.error_), errorMsg_(std::move(other.errorMsg_)), hasValue_(other.hasValue_) {}

    // 拷贝赋值运算符
    Result& operator=(const Result& other) {
        if (this != &other) {
            error_ = other.error_;
            errorMsg_ = other.errorMsg_;
            hasValue_ = other.hasValue_;
        }
        return *this;
    }

    // 移动赋值运算符
    Result& operator=(Result&& other) noexcept {
        if (this != &other) {
            error_ = other.error_;
            errorMsg_ = std::move(other.errorMsg_);
            hasValue_ = other.hasValue_;
        }
        return *this;
    }

    bool hasValue() const noexcept { return hasValue_; }
    explicit operator bool() const noexcept { return hasValue_; }
    ErrorCode error() const noexcept { return error_; }
    const std::string& errorMessage() const noexcept { return errorMsg_; }

private:
    ErrorCode error_ = ErrorCode::Success;
    std::string errorMsg_;
    bool hasValue_;
};

using VoidResult = Result<void>;

// ============================================================================
// 串口类
// ============================================================================

/**
 * @brief 现代C++跨平台串口类
 *
 * @note 使用 open() 方法打开串口，不要使用带参数的构造函数直接打开，
 *       因为构造函数无法返回错误信息。
 */
class CSERIALPORT_API SerialPort {
public:
    /**
     * @brief 默认构造函数
     */
    SerialPort();

    /**
     * @brief 析构函数，自动关闭串口
     */
    ~SerialPort();
    
    // 禁止拷贝
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;
    
    // 允许移动
    SerialPort(SerialPort&& other) noexcept;
    SerialPort& operator=(SerialPort&& other) noexcept;
    
    /**
     * @brief 枚举系统串口
     *
     * @note 默认不主动打开端口，仅根据设备管理器/驱动注册信息判断存在性，
     *       因此不会触发 DTR/RTS 电平变化。这一点很重要：很多 Arduino、ESP32
     *       以及部分 STM32 开发板会把 DTR 拉低当作复位信号，若枚举时打开端口
     *       就会导致设备反复重启。需要精确的占用状态时再把 probeAvailability
     *       设为 true（会短暂打开端口）。
     */
    static std::vector<PortInfo> enumerate(bool probeAvailability = false);

    /// 枚举并返回第 index 个端口信息（用于交互式选择端口）
    static std::optional<PortInfo> portAt(size_t index, bool probeAvailability = false);

    static bool exists(const std::string& portName);
    static std::string version() noexcept { return VERSION_STRING; }

    /// 按端口名查找端口信息，找不到返回 std::nullopt
    static std::optional<PortInfo> findByName(const std::string& portName);

    /// 按 USB VID/PID 查找第一个匹配的端口，常用于自动定位 USB 转串口设备
    static std::optional<PortInfo> findByVidPid(uint16_t vid, uint16_t pid);

    /// 打开前校验配置是否被当前平台支持
    [[nodiscard]] static VoidResult validateConfig(const SerialConfig& config);

    // 打开/关闭
    [[nodiscard]] VoidResult open(const std::string& portName, const SerialConfig& config = SerialConfig::defaultConfig());
    [[nodiscard]] VoidResult close();
    bool isOpen() const noexcept;
    
    // 配置
    SerialConfig config() const noexcept;
    [[nodiscard]] VoidResult setConfig(const SerialConfig& config);
    [[nodiscard]] VoidResult setBaudRate(BaudRate baudRate);
    [[nodiscard]] VoidResult setDataBits(DataBits dataBits);
    [[nodiscard]] VoidResult setStopBits(StopBits stopBits);
    [[nodiscard]] VoidResult setParity(Parity parity);
    [[nodiscard]] VoidResult setFlowControl(FlowControl flowControl);
    [[nodiscard]] VoidResult setReadTimeout(Duration timeout);
    [[nodiscard]] VoidResult setWriteTimeout(Duration timeout);

    // 同步读写
    [[nodiscard]] Result<ByteBuffer> read(size_t maxBytes, std::optional<Duration> timeout = std::nullopt);
    [[nodiscard]] Result<ByteBuffer> readExact(size_t exactBytes, std::optional<Duration> timeout = std::nullopt);
    [[nodiscard]] Result<ByteBuffer> readUntil(Byte delimiter, size_t maxBytes = 4096, std::optional<Duration> timeout = std::nullopt);
    [[nodiscard]] Result<std::string> readLine(size_t maxBytes = 4096, std::optional<Duration> timeout = std::nullopt);

    /// 阻塞等待串口出现可读数据，返回可读字节数（可能为 0 表示超时前无数据）
    /// 与 read() 不同，此方法不消费数据，适合在读取前做就绪判断。
    [[nodiscard]] Result<size_t> waitForData(Duration timeout);

    [[nodiscard]] Result<size_t> write(const Byte* data, size_t size, std::optional<Duration> timeout = std::nullopt);
    [[nodiscard]] Result<size_t> write(const ByteBuffer& data, std::optional<Duration> timeout = std::nullopt);
    [[nodiscard]] Result<size_t> write(const std::string& str, std::optional<Duration> timeout = std::nullopt);
    [[nodiscard]] Result<size_t> writeLine(const std::string& line, std::optional<Duration> timeout = std::nullopt);

    /// 等待发送缓冲区数据全部交给硬件（类似 tcdrain），返回 Timeout 表示未在超时内完成
    [[nodiscard]] VoidResult drain(Duration timeout = Duration(1000));
    
    // 异步读写
    std::future<Result<ByteBuffer>> readAsync(size_t maxBytes);
    std::future<Result<size_t>> writeAsync(ByteBuffer data);
    std::future<Result<size_t>> writeAsync(std::string str);
    
    // 回调模式
    void setDataCallback(DataCallback callback);
    void setEventCallback(EventCallback callback);
    void setErrorCallback(ErrorCallback callback);
    [[nodiscard]] VoidResult startAsyncReceive();
    void stopAsyncReceive();
    bool isAsyncReceiving() const noexcept;

    // 缓冲区操作
    [[nodiscard]] Result<size_t> available() const;
    [[nodiscard]] VoidResult flushInput();
    [[nodiscard]] VoidResult flushOutput();
    [[nodiscard]] VoidResult flush();

    // 控制线
    [[nodiscard]] VoidResult setDTR(bool state);
    [[nodiscard]] VoidResult setRTS(bool state);
    [[nodiscard]] Result<bool> getCTS() const;
    [[nodiscard]] Result<bool> getDSR() const;
    [[nodiscard]] Result<bool> getCD() const;
    [[nodiscard]] Result<bool> getRI() const;

    /// 一次系统调用读取全部控制线状态，减少 4 次 getXxx() 往返
    [[nodiscard]] Result<ModemStatus> modemStatus() const;

    // Break 信号
    [[nodiscard]] VoidResult sendBreak(Duration duration = Duration(250));
    
    // 状态
    std::string portName() const noexcept;
    PortStatistics statistics() const noexcept;
    void resetStatistics() noexcept;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

// ============================================================================
// 串口热插拔监听
// ============================================================================

/**
 * @brief 串口热插拔事件类型
 */
enum class PortChangeType : uint8_t {
    Added = 1,
    Removed = 2
};

using PortChangeCallback = std::function<void(PortChangeType change, const PortInfo& info)>;

/**
 * @brief 串口热插拔监听器
 *
 * 后台线程按固定间隔轮询系统串口列表，检测到新增或移除时回调。
 * 典型用法：
 * @code
 * csp::PortWatcher watcher(csp::Duration(500));
 * watcher.setCallback([](csp::PortChangeType type, const csp::PortInfo& info) {
 *     // type == Added / Removed
 * });
 * watcher.start();
 * @endcode
 *
 * @note 回调在监听线程中执行，回调内可以做耗时操作，但不要在该线程中
 *       析构 watcher 自身（应先 stop()）。
 */
class CSERIALPORT_API PortWatcher {
public:
    explicit PortWatcher(Duration pollInterval = Duration(1000));
    ~PortWatcher();

    PortWatcher(const PortWatcher&) = delete;
    PortWatcher& operator=(const PortWatcher&) = delete;

    /// 设置变更回调，建议在 start() 之前设置
    void setCallback(PortChangeCallback callback);

    /// 启动监听；若已有基线快照，首次轮询不会重复报告已存在的端口
    [[nodiscard]] VoidResult start();

    /// 停止监听并等待线程退出（可从回调内部调用）
    void stop();

    bool isRunning() const noexcept;

    /// 最近一次轮询得到的端口快照，线程安全
    std::vector<PortInfo> ports() const;

    /// 轮询间隔
    Duration pollInterval() const noexcept;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace csp

#endif // CSERIAL_PORT_H
