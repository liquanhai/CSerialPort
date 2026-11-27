/**
 * @file SerialPort.cpp
 * @brief 现代C++跨平台串口通信库实现
 * @author CSerialPort Team
 * @version 3.1.0
 * @date 2026-01-01
 *
 * @copyright MIT License
 */

#include "SerialPort.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <thread>

#if CSERIALPORT_PLATFORM_WINDOWS
    #include <setupapi.h>
    #if defined(_MSC_VER)
        #pragma comment(lib, "setupapi.lib")
    #endif
#elif CSERIALPORT_PLATFORM_POSIX
    #include <dirent.h>
    #include <glob.h>
    #include <limits.h>
    #include <poll.h>
    #include <sys/ioctl.h>
    #include <sys/stat.h>
    #include <sys/types.h>
    #if CSERIALPORT_PLATFORM_MACOS
        #include <IOKit/serial/ioss.h>
    #endif
#endif

namespace csp {

// ============================================================================
// 内部辅助工具
// ============================================================================
namespace detail {

inline bool startsWith(const std::string& text, const char* prefix) {
    const size_t len = std::strlen(prefix);
    return text.size() >= len && text.compare(0, len, prefix) == 0;
}

inline bool endsWith(const std::string& text, const std::string& suffix) {
    return text.size() >= suffix.size() &&
           text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

inline std::string trim(std::string text) {
    auto notSpace = [](unsigned char c) { return std::isspace(c) == 0; };
    text.erase(text.begin(), std::find_if(text.begin(), text.end(), notSpace));
    text.erase(std::find_if(text.rbegin(), text.rend(), notSpace).base(), text.end());
    return text;
}

inline std::string toLower(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

/// 自然序比较："COM2" < "COM10"，避免字典序造成的端口乱序
inline int naturalCompare(const std::string& lhs, const std::string& rhs) {
    size_t i = 0;
    size_t j = 0;
    while (i < lhs.size() && j < rhs.size()) {
        const unsigned char a = static_cast<unsigned char>(lhs[i]);
        const unsigned char b = static_cast<unsigned char>(rhs[j]);
        if (std::isdigit(a) && std::isdigit(b)) {
            size_t iEnd = i;
            size_t jEnd = j;
            while (iEnd < lhs.size() && std::isdigit(static_cast<unsigned char>(lhs[iEnd]))) ++iEnd;
            while (jEnd < rhs.size() && std::isdigit(static_cast<unsigned char>(rhs[jEnd]))) ++jEnd;
            // 跳过前导零
            size_t iNum = i;
            size_t jNum = j;
            while (iNum + 1 < iEnd && lhs[iNum] == '0') ++iNum;
            while (jNum + 1 < jEnd && rhs[jNum] == '0') ++jNum;
            const size_t iLen = iEnd - iNum;
            const size_t jLen = jEnd - jNum;
            if (iLen != jLen) {
                return iLen < jLen ? -1 : 1;
            }
            const int cmp = lhs.compare(iNum, iLen, rhs, jNum, jLen);
            if (cmp != 0) {
                return cmp < 0 ? -1 : 1;
            }
            i = iEnd;
            j = jEnd;
            continue;
        }
        if (a != b) {
            return a < b ? -1 : 1;
        }
        ++i;
        ++j;
    }
    if (i == lhs.size() && j == rhs.size()) return 0;
    return i == lhs.size() ? -1 : 1;
}

inline bool readTextFile(const std::string& path, std::string& out) {
    std::ifstream stream(path, std::ios::in | std::ios::binary);
    if (!stream) {
        return false;
    }
    std::ostringstream buffer;
    buffer << stream.rdbuf();
    out = buffer.str();
    return true;
}

inline bool fileExists(const std::string& path) {
#if CSERIALPORT_PLATFORM_WINDOWS
    const DWORD attrs = GetFileAttributesA(path.c_str());
    return attrs != INVALID_FILE_ATTRIBUTES;
#else
    struct stat st;
    return ::stat(path.c_str(), &st) == 0;
#endif
}

inline Duration remainingTime(std::chrono::steady_clock::time_point start, Duration total) {
    const auto elapsed = std::chrono::duration_cast<Duration>(
        std::chrono::steady_clock::now() - start);
    if (elapsed >= total) {
        return Duration(0);
    }
    return total - elapsed;
}

inline bool isExpired(std::chrono::steady_clock::time_point start, Duration total) {
    if (total.count() <= 0) {
        return true;
    }
    return std::chrono::duration_cast<Duration>(
               std::chrono::steady_clock::now() - start) >= total;
}

#if CSERIALPORT_PLATFORM_WINDOWS
inline std::string wideToUtf8(const wchar_t* text) {
    if (text == nullptr) {
        return {};
    }
    const int length = WideCharToMultiByte(CP_UTF8, 0, text, -1, nullptr, 0, nullptr, nullptr);
    if (length <= 1) {
        return {};
    }
    std::string buffer(static_cast<size_t>(length), '\0');
    WideCharToMultiByte(CP_UTF8, 0, text, -1, &buffer[0], length, nullptr, nullptr);
    buffer.resize(static_cast<size_t>(length) - 1);
    return buffer;
}

/// 取系统错误描述。必须走宽字符版本：FormatMessageA 返回的是本地代码页文本，
/// 在 UTF-8 构建下直接拼接会得到乱码。
inline std::string winErrorMessage(DWORD error) {
    wchar_t buffer[512] = {0};
    const DWORD length = FormatMessageW(
        FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
        nullptr, error, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT),
        buffer, static_cast<DWORD>(sizeof(buffer) / sizeof(buffer[0])), nullptr);
    std::string message = (length > 0) ? detail::trim(wideToUtf8(buffer)) : std::string();
    if (message.empty()) {
        message = "system error " + std::to_string(error);
    }
    return message;
}
#endif

#if CSERIALPORT_PLATFORM_LINUX
/**
 * @brief Linux 自定义波特率支持
 *
 * glibc 的 <termios.h> 与内核头 <asm/termbits.h> 会重复定义 struct termios，
 * 不能同时包含；而标准 termios.h 又不提供 termios2/BOTHER。
 * 这里按内核 ABI 自行声明 termios2，并用 _IOR/_IOW 计算 ioctl 号，
 * 从而在不引入头文件冲突的前提下支持任意波特率（如 250000、1000000）。
 */
namespace linux_termios {
constexpr uint32_t kCbaudMask = 0x100F;
constexpr uint32_t kBother = 0x1000;

struct Termios2 {
    uint32_t c_iflag;
    uint32_t c_oflag;
    uint32_t c_cflag;
    uint32_t c_lflag;
    uint8_t c_line;
    uint8_t c_cc[19];
    uint32_t c_ispeed;
    uint32_t c_ospeed;
};

inline unsigned long tcgets2() { return _IOR('T', 0x2A, Termios2); }
inline unsigned long tcsets2() { return _IOW('T', 0x2B, Termios2); }

/// 设置任意波特率，成功返回 true
inline bool setCustomBaudRate(int fd, uint32_t rate) {
    Termios2 settings;
    std::memset(&settings, 0, sizeof(settings));
    if (ioctl(fd, tcgets2(), &settings) != 0) {
        return false;
    }
    settings.c_cflag &= ~kCbaudMask;
    settings.c_cflag |= kBother;
    settings.c_ispeed = rate;
    settings.c_ospeed = rate;
    return ioctl(fd, tcsets2(), &settings) == 0;
}
} // namespace linux_termios
#endif

#if CSERIALPORT_PLATFORM_POSIX
struct BaudEntry {
    uint32_t rate;
    speed_t speed;
};

inline const BaudEntry* baudTable(size_t& count) {
    static const BaudEntry table[] = {
        {110, B110},     {300, B300},     {600, B600},     {1200, B1200},
        {2400, B2400},   {4800, B4800},   {9600, B9600},   {19200, B19200},
        {38400, B38400}, {57600, B57600}, {115200, B115200},
    #ifdef B230400
        {230400, B230400},
    #endif
    #ifdef B460800
        {460800, B460800},
    #endif
    #ifdef B500000
        {500000, B500000},
    #endif
    #ifdef B576000
        {576000, B576000},
    #endif
    #ifdef B921600
        {921600, B921600},
    #endif
    #ifdef B1000000
        {1000000, B1000000},
    #endif
    #ifdef B1152000
        {1152000, B1152000},
    #endif
    #ifdef B1500000
        {1500000, B1500000},
    #endif
    #ifdef B2000000
        {2000000, B2000000},
    #endif
    #ifdef B2500000
        {2500000, B2500000},
    #endif
    #ifdef B3000000
        {3000000, B3000000},
    #endif
    #ifdef B3500000
        {3500000, B3500000},
    #endif
    #ifdef B4000000
        {4000000, B4000000},
    #endif
    };
    count = sizeof(table) / sizeof(table[0]);
    return table;
}

inline bool lookupSpeed(uint32_t rate, speed_t& speed) {
    size_t count = 0;
    const BaudEntry* table = baudTable(count);
    for (size_t i = 0; i < count; ++i) {
        if (table[i].rate == rate) {
            speed = table[i].speed;
            return true;
        }
    }
    return false;
}

/// 返回支持的波特率列表，用于错误提示
inline std::string supportedBaudRates() {
    size_t count = 0;
    const BaudEntry* table = baudTable(count);
    std::string text;
    for (size_t i = 0; i < count; ++i) {
        if (!text.empty()) {
            text += ", ";
        }
        text += std::to_string(table[i].rate);
    }
    return text;
}
#endif

} // namespace detail

// ============================================================================
// 平台相关实现类
// ============================================================================

class SerialPort::Impl {
public:
    Impl() = default;

    ~Impl() {
        stopAsyncReceive();
        if (receiveThread_.joinable()) {
            // 极端情况：在接收回调中销毁了 SerialPort，无法 join 自身
            receiveThread_.detach();
        }
        closeInternal();
    }

    Impl(const Impl&) = delete;
    Impl& operator=(const Impl&) = delete;

    // ========================================================================
    // 打开/关闭
    // ========================================================================

    VoidResult open(const std::string& portName, const SerialConfig& config) {
        if (portName.empty()) {
            return VoidResult(ErrorCode::InvalidParameter, "Port name must not be empty");
        }

        // 重开前先清理可能残留的接收线程
        stopAsyncReceive();

        std::lock_guard<std::mutex> lock(mutex_);
        if (isOpen_.load()) {
            return VoidResult(ErrorCode::AlreadyOpen, "Port is already open: " + currentPortName());
        }

        auto validation = validateConfigForPlatform(config);
        if (!validation) {
            return validation;
        }

#if CSERIALPORT_PLATFORM_WINDOWS
        const std::string devicePath = toDevicePath(portName);
        handle_ = CreateFileA(devicePath.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                              OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
        if (handle_ == INVALID_HANDLE_VALUE) {
            return makeOpenError(GetLastError(), portName);
        }

        readEvent_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        writeEvent_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        shutdownEvent_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        if (readEvent_ == nullptr || writeEvent_ == nullptr || shutdownEvent_ == nullptr) {
            closeInternal();
            return VoidResult(ErrorCode::OpenFailed, "Failed to create I/O events");
        }

        if (!SetupComm(handle_, static_cast<DWORD>(config.readBufferSize),
                       static_cast<DWORD>(config.writeBufferSize))) {
            closeInternal();
            return VoidResult(ErrorCode::ConfigFailed, "Failed to setup communication buffers");
        }
#else
        fd_ = ::open(portName.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            const int error = errno;
            std::string reason = std::strerror(error);
            switch (error) {
                case ENOENT:
                case ENODEV:
                    return VoidResult(ErrorCode::PortNotFound,
                                      "Port not found: " + portName + " (" + reason + ")");
                case EACCES:
                case EPERM:
                    return VoidResult(ErrorCode::PermissionDenied,
                                      "Access denied: " + portName +
                                          " (check dialout group membership or udev rules: " +
                                          reason + ")");
                case EBUSY:
                    return VoidResult(ErrorCode::PortBusy,
                                      "Port is busy: " + portName + " (" + reason + ")");
                default:
                    return VoidResult(ErrorCode::OpenFailed,
                                      "Failed to open " + portName + ": " + reason);
            }
        }

        if (tcgetattr(fd_, &originalTermios_) != 0) {
            const int error = errno;
            ::close(fd_);
            fd_ = -1;
            return VoidResult(ErrorCode::ConfigFailed,
                              "Failed to read terminal attributes: " + std::string(std::strerror(error)));
        }
        termiosSaved_ = true;

        // 清除非阻塞标志，超时全部由 poll() 控制
        const int flags = fcntl(fd_, F_GETFL, 0);
        if (flags >= 0) {
            fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);
        }
#endif

        auto applied = applyConfigLocked(config);
        if (!applied) {
            closeInternal();
            return applied;
        }

        {
            std::lock_guard<std::mutex> meta(metaMutex_);
            config_ = config;
            portName_ = portName;
        }
        isOpen_.store(true);
        statistics_.reset();
        return VoidResult();
    }

    VoidResult close() {
        // 先停线程再拿 I/O 锁：接收线程的回调可能调用 close()/stopAsyncReceive()
        stopAsyncReceive();

        std::lock_guard<std::mutex> lock(mutex_);
        closeInternal();
        return VoidResult();
    }

    bool isOpen() const noexcept {
        return isOpen_.load(std::memory_order_acquire);
    }

    SerialConfig config() const noexcept {
        std::lock_guard<std::mutex> lock(metaMutex_);
        return config_;
    }

    std::string portName() const noexcept {
        std::lock_guard<std::mutex> lock(metaMutex_);
        return portName_;
    }

    VoidResult setConfig(const SerialConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return VoidResult(ErrorCode::NotOpen, "Port is not open");
        }
        auto validation = validateConfigForPlatform(config);
        if (!validation) {
            return validation;
        }
        auto applied = applyConfigLocked(config);
        if (!applied) {
            return applied;
        }
        std::lock_guard<std::mutex> meta(metaMutex_);
        config_ = config;
        return VoidResult();
    }

    // ========================================================================
    // 同步读取
    // ========================================================================

    Result<ByteBuffer> read(size_t maxBytes, std::optional<Duration> timeout) {
        std::lock_guard<std::mutex> lock(mutex_);
        return readLocked(maxBytes, timeout.value_or(configUnlocked().readTimeout));
    }

    Result<ByteBuffer> readExact(size_t exactBytes, std::optional<Duration> timeout) {
        if (exactBytes == 0) {
            return Result<ByteBuffer>(ByteBuffer{});
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return Result<ByteBuffer>(ErrorCode::NotOpen, "Port is not open");
        }

        const Duration total = timeout.value_or(configUnlocked().readTimeout);
        const auto start = std::chrono::steady_clock::now();

        ByteBuffer result;
        result.reserve(exactBytes);

        while (result.size() < exactBytes) {
            Duration remaining = detail::remainingTime(start, total);
            if (total.count() > 0 && remaining.count() == 0) {
                return Result<ByteBuffer>(ErrorCode::Timeout,
                    "Read exact timeout, received " + std::to_string(result.size()) +
                    " of " + std::to_string(exactBytes) + " bytes");
            }

            auto chunk = readLocked(exactBytes - result.size(), total.count() > 0 ? remaining : Duration(0));
            if (!chunk) {
                if (chunk.error() == ErrorCode::Timeout && !result.empty()) {
                    return Result<ByteBuffer>(ErrorCode::Timeout,
                        "Read exact timeout, received " + std::to_string(result.size()) +
                        " of " + std::to_string(exactBytes) + " bytes");
                }
                return chunk;
            }

            auto& data = chunk.value();
            if (data.empty()) {
                // 无数据且未超时（0 超时表示阻塞模式），继续等待
                continue;
            }
            result.insert(result.end(), data.begin(), data.end());
        }

        return Result<ByteBuffer>(std::move(result));
    }

    Result<ByteBuffer> readUntil(Byte delimiter, size_t maxBytes, std::optional<Duration> timeout) {
        std::lock_guard<std::mutex> lock(mutex_);
        return readUntilLocked(delimiter, maxBytes, timeout.value_or(configUnlocked().readTimeout));
    }

    Result<std::string> readLine(size_t maxBytes, std::optional<Duration> timeout) {
        auto result = readUntil(static_cast<Byte>('\n'), maxBytes, timeout);
        if (!result) {
            return Result<std::string>(result.error(), result.errorMessage());
        }

        std::string line(result.value().begin(), result.value().end());
        while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) {
            line.pop_back();
        }
        return Result<std::string>(std::move(line));
    }

    Result<size_t> waitForData(Duration timeout) {
        if (!isOpen_.load()) {
            return Result<size_t>(ErrorCode::NotOpen, "Port is not open");
        }

        // timeout <= 0 表示无限等待
        const bool hasDeadline = timeout.count() > 0;
        const auto start = std::chrono::steady_clock::now();

        while (true) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!isOpen_.load()) {
                    return Result<size_t>(ErrorCode::NotOpen, "Port is not open");
                }

#if CSERIALPORT_PLATFORM_WINDOWS
                COMSTAT comstat;
                DWORD errors = 0;
                if (!ClearCommError(handle_, &errors, &comstat)) {
                    return Result<size_t>(ErrorCode::ReadFailed,
                                          "Failed to query available bytes");
                }
                if (comstat.cbInQue > 0) {
                    return Result<size_t>(static_cast<size_t>(comstat.cbInQue));
                }
#else
                int bytes = 0;
                if (ioctl(fd_, FIONREAD, &bytes) < 0) {
                    return Result<size_t>(ErrorCode::ReadFailed,
                                          "Failed to query available bytes");
                }
                if (bytes > 0) {
                    return Result<size_t>(static_cast<size_t>(bytes));
                }
#endif
            }

            if (hasDeadline && detail::isExpired(start, timeout)) {
                return Result<size_t>(static_cast<size_t>(0));
            }
            // 分片睡眠，既能让出锁给写入，也能及时感知关闭
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    // ========================================================================
    // 同步写入
    // ========================================================================

    Result<size_t> write(const Byte* data, size_t size, std::optional<Duration> timeout) {
        if (data == nullptr && size > 0) {
            return Result<size_t>(ErrorCode::InvalidParameter, "Null data pointer");
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return Result<size_t>(ErrorCode::NotOpen, "Port is not open");
        }
        if (size == 0) {
            return Result<size_t>(static_cast<size_t>(0));
        }

        const Duration total = timeout.value_or(configUnlocked().writeTimeout);
        const auto start = std::chrono::steady_clock::now();
        size_t totalWritten = 0;

        while (totalWritten < size) {
            Duration remaining = detail::remainingTime(start, total);
            if (total.count() > 0 && remaining.count() == 0) {
                break;
            }

            size_t written = 0;
            auto step = writeOnceLocked(data + totalWritten, size - totalWritten,
                                        total.count() > 0 ? remaining : Duration(0), written);
            totalWritten += written;

            if (!step) {
                if (totalWritten > 0) {
                    break;
                }
                return Result<size_t>(step.error(), step.errorMessage());
            }
        }

        statistics_.bytesSent.fetch_add(totalWritten, std::memory_order_relaxed);
        if (totalWritten > 0) {
            statistics_.updateLastActivity();
        }

        if (totalWritten < size) {
            return Result<size_t>(ErrorCode::Timeout,
                "Partial write: " + std::to_string(totalWritten) + " of " +
                std::to_string(size) + " bytes");
        }
        return Result<size_t>(totalWritten);
    }

    Result<size_t> write(const ByteBuffer& data, std::optional<Duration> timeout) {
        return write(data.data(), data.size(), timeout);
    }

    Result<size_t> write(const std::string& str, std::optional<Duration> timeout) {
        return write(reinterpret_cast<const Byte*>(str.data()), str.size(), timeout);
    }

    Result<size_t> writeLine(const std::string& line, std::optional<Duration> timeout) {
        const std::string data = line + "\r\n";
        return write(reinterpret_cast<const Byte*>(data.data()), data.size(), timeout);
    }

    VoidResult drain(Duration timeout) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return VoidResult(ErrorCode::NotOpen, "Port is not open");
        }

        const auto start = std::chrono::steady_clock::now();
#if CSERIALPORT_PLATFORM_WINDOWS
        // 注意: 不能用 FlushFileBuffers —— 对串口它会一直阻塞到数据全部发出，
        // 在硬件流控被对端拉住（或设备已拔出）时无法响应超时。
        // 这里改为轮询 COMSTAT.cbOutQue，等待发送队列自然排空。
        while (true) {
            COMSTAT comstat;
            DWORD errors = 0;
            if (!ClearCommError(handle_, &errors, &comstat)) {
                return VoidResult(ErrorCode::WriteFailed, "Failed to query output queue");
            }
            if (comstat.cbOutQue == 0) {
                return VoidResult();
            }
            if (timeout.count() > 0 && detail::isExpired(start, timeout)) {
                return VoidResult(ErrorCode::Timeout,
                                  "Drain timeout, " + std::to_string(comstat.cbOutQue) +
                                      " bytes still queued");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
#else
        while (true) {
            if (tcdrain(fd_) == 0) {
                return VoidResult();
            }
            if (errno != EINTR) {
                return VoidResult(ErrorCode::WriteFailed, "tcdrain failed");
            }
            if (timeout.count() > 0 && detail::isExpired(start, timeout)) {
                return VoidResult(ErrorCode::Timeout, "Drain timeout");
            }
        }
#endif
    }

    // ========================================================================
    // 异步操作
    // ========================================================================

    std::future<Result<ByteBuffer>> readAsync(size_t maxBytes) {
        return std::async(std::launch::async, [this, maxBytes]() {
            return read(maxBytes, std::nullopt);
        });
    }

    std::future<Result<size_t>> writeAsync(ByteBuffer data) {
        return std::async(std::launch::async, [this, data = std::move(data)]() {
            return write(data.data(), data.size(), std::nullopt);
        });
    }

    std::future<Result<size_t>> writeAsync(std::string str) {
        return std::async(std::launch::async, [this, str = std::move(str)]() {
            return write(reinterpret_cast<const Byte*>(str.data()), str.size(), std::nullopt);
        });
    }

    // ========================================================================
    // 回调模式
    // ========================================================================

    void setDataCallback(DataCallback callback) {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        dataCallback_ = std::move(callback);
    }

    void setEventCallback(EventCallback callback) {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        eventCallback_ = std::move(callback);
    }

    void setErrorCallback(ErrorCallback callback) {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        errorCallback_ = std::move(callback);
    }

    VoidResult startAsyncReceive() {
        {
            std::lock_guard<std::mutex> lock(lifecycleMutex_);
            if (!isOpen_.load()) {
                return VoidResult(ErrorCode::NotOpen, "Port is not open");
            }
            if (receiving_.load()) {
                return VoidResult();
            }
            // 上一轮线程可能因错误自行退出但仍未回收，先 join 再复用句柄，
            // 否则给 joinable 的 std::thread 赋值会触发 std::terminate。
            if (receiveThread_.joinable()) {
                if (receiveThread_.get_id() == std::this_thread::get_id()) {
                    return VoidResult(ErrorCode::AlreadyOpen,
                                      "Cannot restart async receive from its own callback");
                }
                receiveThread_.join();
            }
            receiving_.store(true);
        }

#if CSERIALPORT_PLATFORM_WINDOWS
        if (shutdownEvent_ != nullptr) {
            ResetEvent(shutdownEvent_);
        }
#endif

        try {
            receiveThread_ = std::thread([this]() { receiveLoop(); });
        } catch (const std::exception& ex) {
            receiving_.store(false);
            return VoidResult(ErrorCode::Unknown, std::string("Failed to start receive thread: ") + ex.what());
        }
        return VoidResult();
    }

    void stopAsyncReceive() {
        std::thread worker;
        {
            std::lock_guard<std::mutex> lock(lifecycleMutex_);
            receiving_.store(false, std::memory_order_release);
            if (receiveThread_.joinable()) {
                if (receiveThread_.get_id() == std::this_thread::get_id()) {
                    // 从接收回调内部调用：不能 join 自己，
                    // 保留 joinable 句柄，由下一次 stop()/析构完成回收
                } else {
                    worker = std::move(receiveThread_);
                }
            }
        }

#if CSERIALPORT_PLATFORM_WINDOWS
        // 唤醒阻塞在 overlapped 读上的接收线程
        if (shutdownEvent_ != nullptr) {
            SetEvent(shutdownEvent_);
        }
#endif

        if (worker.joinable()) {
            worker.join();
        }
    }

    bool isAsyncReceiving() const noexcept {
        return receiving_.load(std::memory_order_acquire);
    }

    // ========================================================================
    // 缓冲区操作
    // ========================================================================

    Result<size_t> available() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return Result<size_t>(ErrorCode::NotOpen, "Port is not open");
        }

#if CSERIALPORT_PLATFORM_WINDOWS
        COMSTAT comstat;
        DWORD errors = 0;
        if (!ClearCommError(handle_, &errors, &comstat)) {
            return Result<size_t>(ErrorCode::ReadFailed, "Failed to query available bytes");
        }
        return Result<size_t>(static_cast<size_t>(comstat.cbInQue) + pushback_.size());
#else
        int bytes = 0;
        if (ioctl(fd_, FIONREAD, &bytes) < 0) {
            return Result<size_t>(ErrorCode::ReadFailed, "Failed to query available bytes");
        }
        return Result<size_t>(static_cast<size_t>(bytes) + pushback_.size());
#endif
    }

    VoidResult flushInput() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return VoidResult(ErrorCode::NotOpen, "Port is not open");
        }

        pushback_.clear();
#if CSERIALPORT_PLATFORM_WINDOWS
        if (!PurgeComm(handle_, PURGE_RXCLEAR | PURGE_RXABORT)) {
            return VoidResult(ErrorCode::ReadFailed, "Failed to flush input buffer");
        }
#else
        if (tcflush(fd_, TCIFLUSH) != 0) {
            return VoidResult(ErrorCode::ReadFailed, "Failed to flush input buffer");
        }
#endif
        return VoidResult();
    }

    VoidResult flushOutput() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return VoidResult(ErrorCode::NotOpen, "Port is not open");
        }

#if CSERIALPORT_PLATFORM_WINDOWS
        if (!PurgeComm(handle_, PURGE_TXCLEAR | PURGE_TXABORT)) {
            return VoidResult(ErrorCode::WriteFailed, "Failed to flush output buffer");
        }
#else
        if (tcflush(fd_, TCOFLUSH) != 0) {
            return VoidResult(ErrorCode::WriteFailed, "Failed to flush output buffer");
        }
#endif
        return VoidResult();
    }

    VoidResult flush() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return VoidResult(ErrorCode::NotOpen, "Port is not open");
        }

        pushback_.clear();
#if CSERIALPORT_PLATFORM_WINDOWS
        if (!PurgeComm(handle_, PURGE_RXCLEAR | PURGE_RXABORT | PURGE_TXCLEAR | PURGE_TXABORT)) {
            return VoidResult(ErrorCode::WriteFailed, "Failed to flush buffers");
        }
#else
        if (tcflush(fd_, TCIOFLUSH) != 0) {
            return VoidResult(ErrorCode::WriteFailed, "Failed to flush buffers");
        }
#endif
        return VoidResult();
    }

    // ========================================================================
    // 控制线
    // ========================================================================

    VoidResult setDTR(bool state) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return VoidResult(ErrorCode::NotOpen, "Port is not open");
        }

#if CSERIALPORT_PLATFORM_WINDOWS
        if (!EscapeCommFunction(handle_, state ? SETDTR : CLRDTR)) {
            return VoidResult(ErrorCode::ConfigFailed, "Failed to set DTR");
        }
#else
        int status = 0;
        if (ioctl(fd_, TIOCMGET, &status) < 0) {
            return VoidResult(ErrorCode::ConfigFailed, "Failed to read modem status");
        }
        status = state ? (status | TIOCM_DTR) : (status & ~TIOCM_DTR);
        if (ioctl(fd_, TIOCMSET, &status) < 0) {
            return VoidResult(ErrorCode::ConfigFailed, "Failed to set DTR");
        }
#endif
        return VoidResult();
    }

    VoidResult setRTS(bool state) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return VoidResult(ErrorCode::NotOpen, "Port is not open");
        }

#if CSERIALPORT_PLATFORM_WINDOWS
        if (!EscapeCommFunction(handle_, state ? SETRTS : CLRRTS)) {
            return VoidResult(ErrorCode::ConfigFailed, "Failed to set RTS");
        }
#else
        int status = 0;
        if (ioctl(fd_, TIOCMGET, &status) < 0) {
            return VoidResult(ErrorCode::ConfigFailed, "Failed to read modem status");
        }
        status = state ? (status | TIOCM_RTS) : (status & ~TIOCM_RTS);
        if (ioctl(fd_, TIOCMSET, &status) < 0) {
            return VoidResult(ErrorCode::ConfigFailed, "Failed to set RTS");
        }
#endif
        return VoidResult();
    }

    Result<bool> getCTS() const { return modemLine(&ModemStatus::cts, "CTS"); }
    Result<bool> getDSR() const { return modemLine(&ModemStatus::dsr, "DSR"); }
    Result<bool> getCD() const { return modemLine(&ModemStatus::cd, "CD"); }
    Result<bool> getRI() const { return modemLine(&ModemStatus::ri, "RI"); }

    Result<ModemStatus> modemStatus() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return Result<ModemStatus>(ErrorCode::NotOpen, "Port is not open");
        }

        ModemStatus status;
#if CSERIALPORT_PLATFORM_WINDOWS
        DWORD lines = 0;
        if (!GetCommModemStatus(handle_, &lines)) {
            return Result<ModemStatus>(ErrorCode::ReadFailed, "Failed to read modem status");
        }
        status.cts = (lines & MS_CTS_ON) != 0;
        status.dsr = (lines & MS_DSR_ON) != 0;
        status.cd = (lines & MS_RLSD_ON) != 0;
        status.ri = (lines & MS_RING_ON) != 0;
#else
        int lines = 0;
        if (ioctl(fd_, TIOCMGET, &lines) < 0) {
            // 伪终端等虚拟设备不实现 TIOCMGET，这属于“不支持”而非“读失败”
            if (errno == ENOTTY || errno == EINVAL) {
                return Result<ModemStatus>(ErrorCode::Unsupported,
                                           "Modem status is not available on this device "
                                           "(virtual port or unsupported driver)");
            }
            return Result<ModemStatus>(ErrorCode::ReadFailed, "Failed to read modem status");
        }
        status.cts = (lines & TIOCM_CTS) != 0;
        status.dsr = (lines & TIOCM_DSR) != 0;
        status.cd = (lines & TIOCM_CD) != 0;
        status.ri = (lines & TIOCM_RI) != 0;
#endif
        return Result<ModemStatus>(status);
    }

    VoidResult sendBreak(Duration duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return VoidResult(ErrorCode::NotOpen, "Port is not open");
        }

#if CSERIALPORT_PLATFORM_WINDOWS
        if (!SetCommBreak(handle_)) {
            return VoidResult(ErrorCode::WriteFailed, "Failed to start break signal");
        }
        if (duration.count() > 0) {
            std::this_thread::sleep_for(duration);
        }
        if (!ClearCommBreak(handle_)) {
            return VoidResult(ErrorCode::WriteFailed, "Failed to stop break signal");
        }
#else
        if (duration.count() <= 0) {
            if (tcsendbreak(fd_, 0) < 0) {
                return VoidResult(ErrorCode::WriteFailed, "Failed to send break signal");
            }
        } else {
            if (ioctl(fd_, TIOCSBRK, 0) < 0) {
                return VoidResult(ErrorCode::WriteFailed, "Failed to start break signal");
            }
            std::this_thread::sleep_for(duration);
            if (ioctl(fd_, TIOCCBRK, 0) < 0) {
                return VoidResult(ErrorCode::WriteFailed, "Failed to stop break signal");
            }
        }
#endif
        return VoidResult();
    }

    // ========================================================================
    // 状态
    // ========================================================================

    PortStatistics statistics() const noexcept {
        return statistics_;
    }

    void resetStatistics() noexcept {
        statistics_.reset();
    }

    // ========================================================================
    // 静态方法：枚举与设备探测
    // ========================================================================

    static std::vector<PortInfo> enumerate(bool probeAvailability) {
        std::vector<PortInfo> ports;

#if CSERIALPORT_PLATFORM_WINDOWS
        ports = enumerateWindows(probeAvailability);
#elif CSERIALPORT_PLATFORM_MACOS
        ports = enumerateMacOS(probeAvailability);
#else
        ports = enumeratePosix(probeAvailability);
#endif

        // 去重（同名端口只保留第一个）并按端口号自然排序
        std::sort(ports.begin(), ports.end(), [](const PortInfo& lhs, const PortInfo& rhs) {
            return detail::naturalCompare(lhs.portName, rhs.portName) < 0;
        });
        ports.erase(std::unique(ports.begin(), ports.end(),
                                [](const PortInfo& lhs, const PortInfo& rhs) {
                                    return lhs.portName == rhs.portName;
                                }),
                    ports.end());
        return ports;
    }

    static bool exists(const std::string& portName) {
        if (portName.empty()) {
            return false;
        }
#if CSERIALPORT_PLATFORM_WINDOWS
        const std::string devicePath = toDevicePath(portName);
        HANDLE handle = CreateFileA(devicePath.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                                    OPEN_EXISTING, 0, nullptr);
        if (handle != INVALID_HANDLE_VALUE) {
            CloseHandle(handle);
            return true;
        }
        const DWORD error = GetLastError();
        // 被占用或权限不足说明设备存在
        return error == ERROR_ACCESS_DENIED || error == ERROR_SHARING_VIOLATION;
#else
        struct stat st;
        return ::stat(portName.c_str(), &st) == 0 && S_ISCHR(st.st_mode);
#endif
    }

private:
    // ========================================================================
    // 内部辅助
    // ========================================================================

    SerialConfig configUnlocked() const {
        std::lock_guard<std::mutex> lock(metaMutex_);
        return config_;
    }

    std::string currentPortName() const {
        std::lock_guard<std::mutex> lock(metaMutex_);
        return portName_;
    }

    VoidResult validateConfigForPlatform(const SerialConfig& config) const {
        const std::string message = config.validateMessage();
        if (!message.empty()) {
            return VoidResult(ErrorCode::InvalidParameter, message);
        }

#if CSERIALPORT_PLATFORM_POSIX
        if (config.stopBits == StopBits::OneHalf) {
            return VoidResult(ErrorCode::InvalidParameter,
                              "1.5 stop bits is not supported on this platform");
        }
        if (config.parity == Parity::Mark || config.parity == Parity::Space) {
            return VoidResult(ErrorCode::InvalidParameter,
                              "Mark/Space parity is not supported on this platform");
        }
        speed_t speed = B0;
        if (!detail::lookupSpeed(config.getBaudRateValue(), speed)) {
            return VoidResult(ErrorCode::InvalidParameter,
                              "Unsupported baud rate: " + std::to_string(config.getBaudRateValue()) +
                              " (supported: " + detail::supportedBaudRates() + ")");
        }
#endif
        return VoidResult();
    }

    Result<bool> modemLine(bool ModemStatus::*member, const char* name) const {
        auto status = modemStatus();
        if (!status) {
            return Result<bool>(status.error(), std::string("Failed to read ") + name + ": " +
                                                   status.errorMessage());
        }
        return Result<bool>(status.value().*member);
    }

#if CSERIALPORT_PLATFORM_WINDOWS
    static std::string toDevicePath(const std::string& portName) {
        // 已经是设备路径形式（\\.\COM3）时不重复加前缀
        if (detail::startsWith(portName, "\\\\")) {
            return portName;
        }
        return "\\\\.\\" + portName;
    }

    static VoidResult makeOpenError(DWORD error, const std::string& portName) {
        const std::string reason = detail::winErrorMessage(error);
        switch (error) {
            case ERROR_FILE_NOT_FOUND:
            case ERROR_PATH_NOT_FOUND:
            case ERROR_INVALID_NAME:
                return VoidResult(ErrorCode::PortNotFound,
                                  "Port not found: " + portName + " (" + reason + ")");
            case ERROR_ACCESS_DENIED:
                return VoidResult(ErrorCode::PermissionDenied,
                                  "Access denied: " + portName +
                                      " (the port may be in use by another application: " +
                                      reason + ")");
            case ERROR_SHARING_VIOLATION:
            case ERROR_BUSY:
                return VoidResult(ErrorCode::PortBusy,
                                  "Port is busy: " + portName + " (" + reason + ")");
            default:
                return VoidResult(ErrorCode::OpenFailed,
                                  "Failed to open " + portName + ": " + reason);
        }
    }

    static std::string queryDeviceProperty(HDEVINFO deviceInfo, SP_DEVINFO_DATA& data, DWORD property) {
        char buffer[1024] = {0};
        DWORD required = 0;
        DWORD type = 0;
        if (SetupDiGetDeviceRegistryPropertyA(deviceInfo, &data, property, &type,
                                              reinterpret_cast<PBYTE>(buffer),
                                              static_cast<DWORD>(sizeof(buffer)), &required)) {
            return detail::trim(std::string(buffer));
        }
        return {};
    }

    /// 从形如 "USB\VID_1A86&PID_7523&MI_00\6&1c3f0a5&0&0000" 的实例 ID 中提取父设备路径
    /// 便于用 SetupDiGetDeviceProperty 读取总线报告的厂商/序列号
    static std::vector<PortInfo> enumerateWindows(bool probeAvailability) {
        std::vector<PortInfo> ports;

        // 串口设备安装类 GUID {4D36E978-E325-11CE-BFC1-08002BE10318}
        // 手工定义而不引用 GUID_DEVCLASS_PORTS，避免 MinGW 等工具链缺少该符号
        static const GUID serialPortClassGuid = {
            0x4D36E978, 0xE325, 0x11CE,
            {0xBF, 0xC1, 0x08, 0x00, 0x2B, 0xE1, 0x03, 0x18}
        };

        HDEVINFO deviceInfo = SetupDiGetClassDevsA(&serialPortClassGuid, nullptr, nullptr,
                                                    DIGCF_PRESENT);
        if (deviceInfo == INVALID_HANDLE_VALUE) {
            return ports;
        }

        SP_DEVINFO_DATA infoData;
        infoData.cbSize = sizeof(SP_DEVINFO_DATA);

        for (DWORD index = 0; SetupDiEnumDeviceInfo(deviceInfo, index, &infoData); ++index) {
            HKEY key = SetupDiOpenDevRegKey(deviceInfo, &infoData, DICS_FLAG_GLOBAL, 0,
                                            DIREG_DEV, KEY_READ);
            if (key == INVALID_HANDLE_VALUE) {
                continue;
            }

            char portNameBuffer[256] = {0};
            DWORD portNameSize = sizeof(portNameBuffer);
            DWORD type = 0;
            const LONG queryResult = RegQueryValueExA(key, "PortName", nullptr, &type,
                                                      reinterpret_cast<LPBYTE>(portNameBuffer),
                                                      &portNameSize);
            RegCloseKey(key);

            if (queryResult != ERROR_SUCCESS || portNameBuffer[0] == '\0') {
                continue;
            }

            PortInfo info;
            info.portName = portNameBuffer;
            info.description = queryDeviceProperty(deviceInfo, infoData, SPDRP_FRIENDLYNAME);
            if (info.description.empty()) {
                info.description = queryDeviceProperty(deviceInfo, infoData, SPDRP_DEVICEDESC);
            }
            info.manufacturer = queryDeviceProperty(deviceInfo, infoData, SPDRP_MFG);
            info.hardwareId = queryDeviceProperty(deviceInfo, infoData, SPDRP_HARDWAREID);

            // 实例 ID 形如 "USB\VID_1A86&PID_7523\6&2b655188&0&3"。
            // 末段只有在是真正序列号时才有意义（如 FTDI 的 "A50285BI"）；
            // 含 '&' 的末段是总线枚举出的位置路径，随插拔位置变化，
            // 不能当作设备身份，因此不写入 serialNumber。完整实例 ID
            // 保存在 instanceId 中，可用于区分同型号的多个设备。
            char instanceId[512] = {0};
            if (SetupDiGetDeviceInstanceIdA(deviceInfo, &infoData, instanceId,
                                            static_cast<DWORD>(sizeof(instanceId)), nullptr) &&
                instanceId[0] != '\0') {
                info.instanceId = instanceId;
                if (info.hardwareId.empty()) {
                    info.hardwareId = instanceId;
                }
                const std::string id(instanceId);
                const size_t lastSlash = id.rfind('\\');
                if (lastSlash != std::string::npos && lastSlash + 1 < id.size()) {
                    const std::string suffix = id.substr(lastSlash + 1);
                    if (suffix.find('&') == std::string::npos && suffix.size() >= 4) {
                        info.serialNumber = suffix;
                    }
                }
            }

            uint16_t vid = 0;
            uint16_t pid = 0;
            if (parseUsbIds(info.hardwareId, vid, pid)) {
                info.vid = vid;
                info.pid = pid;
                info.isUsb = true;
            }

            // 默认不打开端口，避免 DTR 抖动复位板卡
            info.isAvailable = probeAvailability ? probePortAvailability(info.portName) : true;
            ports.push_back(std::move(info));
        }

        SetupDiDestroyDeviceInfoList(deviceInfo);
        return ports;
    }

    static bool probePortAvailability(const std::string& portName) {
        const std::string devicePath = toDevicePath(portName);
        HANDLE handle = CreateFileA(devicePath.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                                    OPEN_EXISTING, 0, nullptr);
        if (handle != INVALID_HANDLE_VALUE) {
            CloseHandle(handle);
            return true;
        }
        const DWORD error = GetLastError();
        // 被其他程序占用时设备依然存在，只是当前不可用
        return error != ERROR_FILE_NOT_FOUND && error != ERROR_PATH_NOT_FOUND &&
               error != ERROR_ACCESS_DENIED && error != ERROR_SHARING_VIOLATION;
    }
#endif

#if CSERIALPORT_PLATFORM_POSIX
    static bool probeAvailabilityPosix(const std::string& portName) {
        const int fd = ::open(portName.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd >= 0) {
            ::close(fd);
            return true;
        }
        return errno == EBUSY || errno == EACCES;
    }

    /// 读取 USB 设备的 sysfs 元信息（厂商、产品、序列号、VID/PID）
    static void fillUsbInfoFromSysfs(const std::string& portName, PortInfo& info) {
        const std::string deviceName = portName.substr(portName.rfind('/') + 1);
        const std::string sysPath = "/sys/class/tty/" + deviceName + "/device";
        char resolved[PATH_MAX] = {0};
        if (::realpath(sysPath.c_str(), resolved) == nullptr) {
            return;
        }

        std::string directory(resolved);
        for (int depth = 0; depth < 4 && !directory.empty(); ++depth) {
            std::string vid;
            std::string pid;
            if (!detail::fileExists(directory + "/idVendor")) {
                const size_t slash = directory.rfind('/');
                if (slash == std::string::npos || slash == 0) {
                    break;
                }
                directory.resize(slash);
                continue;
            }

            auto readValue = [](const std::string& path) {
                std::string value;
                if (!detail::readTextFile(path, value)) {
                    return std::string();
                }
                return detail::trim(value);
            };

            vid = readValue(directory + "/idVendor");
            pid = readValue(directory + "/idProduct");
            if (!vid.empty() && !pid.empty()) {
                info.vid = static_cast<uint16_t>(std::strtoul(vid.c_str(), nullptr, 16));
                info.pid = static_cast<uint16_t>(std::strtoul(pid.c_str(), nullptr, 16));
                info.isUsb = true;
            }
            info.manufacturer = readValue(directory + "/manufacturer");
            info.serialNumber = readValue(directory + "/serial");
            info.instanceId = directory;
            const std::string product = readValue(directory + "/product");
            if (!product.empty()) {
                info.description = product;
            }
            return;
        }
    }

    static std::string readDriverName(const std::string& portName) {
        const std::string deviceName = portName.substr(portName.rfind('/') + 1);
        const std::string linkPath = "/sys/class/tty/" + deviceName + "/device/driver";
        char resolved[PATH_MAX] = {0};
        if (::realpath(linkPath.c_str(), resolved) == nullptr) {
            return {};
        }
        const std::string driver(resolved);
        const size_t slash = driver.rfind('/');
        return slash == std::string::npos ? driver : driver.substr(slash + 1);
    }

    static std::vector<PortInfo> enumeratePosix(bool probeAvailability) {
        std::vector<PortInfo> ports;

        static const char* patterns[] = {
            "/dev/ttyS*", "/dev/ttyUSB*", "/dev/ttyACM*", "/dev/ttyAMA*",
            "/dev/ttyTHS*", "/dev/ttyPS*", "/dev/rfcomm*", "/dev/ttyXRUSB*",
            "/dev/ttyCH9344USB*", "/dev/ttyAP*", "/dev/ttyGS*",
        };

        for (const char* pattern : patterns) {
            glob_t globResult;
            std::memset(&globResult, 0, sizeof(globResult));
            if (glob(pattern, GLOB_NOSORT, nullptr, &globResult) != 0) {
                globfree(&globResult);
                continue;
            }
            for (size_t i = 0; i < globResult.gl_pathc; ++i) {
                PortInfo info;
                info.portName = globResult.gl_pathv[i];
                info.description = readDriverName(info.portName);
                fillUsbInfoFromSysfs(info.portName, info);
                info.isAvailable = probeAvailability ? probeAvailabilityPosix(info.portName) : true;
                ports.push_back(std::move(info));
            }
            globfree(&globResult);
        }

        return ports;
    }
#endif

#if CSERIALPORT_PLATFORM_MACOS
    static std::vector<PortInfo> enumerateMacOS(bool probeAvailability) {
        std::vector<PortInfo> ports;
        CFMutableDictionaryRef matching = IOServiceMatching(kIOSerialBSDServiceValue);
        if (matching == nullptr) {
            return ports;
        }
        CFDictionarySetValue(matching, CFSTR(kIOSerialBSDTypeKey), CFSTR(kIOSerialBSDAllTypes));

        io_iterator_t iterator = IO_OBJECT_NULL;
        if (IOServiceGetMatchingServices(kIOMainPortDefault, matching, &iterator) != KERN_SUCCESS) {
            return ports;
        }

        io_object_t service = IO_OBJECT_NULL;
        while ((service = IOIteratorNext(iterator)) != IO_OBJECT_NULL) {
            PortInfo info;
            CFTypeRef pathRef = IORegistryEntryCreateCFProperty(service, CFSTR(kIODialinDeviceKey),
                                                                kCFAllocatorDefault, 0);
            if (pathRef != nullptr) {
                if (CFGetTypeID(pathRef) == CFStringGetTypeID()) {
                    char buffer[PATH_MAX] = {0};
                    if (CFStringGetCString(static_cast<CFStringRef>(pathRef), buffer,
                                           sizeof(buffer), kCFStringEncodingUTF8)) {
                        info.portName = buffer;
                    }
                }
                CFRelease(pathRef);
            }

            CFTypeRef nameRef = IORegistryEntryCreateCFProperty(service, CFSTR(kIOTTYDeviceKey),
                                                                 kCFAllocatorDefault, 0);
            if (nameRef != nullptr) {
                if (CFGetTypeID(nameRef) == CFStringGetTypeID()) {
                    char buffer[512] = {0};
                    if (CFStringGetCString(static_cast<CFStringRef>(nameRef), buffer,
                                           sizeof(buffer), kCFStringEncodingUTF8)) {
                        info.description = buffer;
                    }
                }
                CFRelease(nameRef);
            }

            if (!info.portName.empty()) {
                info.isAvailable = probeAvailability ? probeAvailabilityPosix(info.portName) : true;
                ports.push_back(std::move(info));
            }
            IOObjectRelease(service);
        }
        IOObjectRelease(iterator);

        // 补充常见的虚拟串口（部分驱动不注册到 IOKit 串口服务）
        static const char* extraPaths[] = {
            "/dev/tty.usbserial", "/dev/tty.wchusbserial", "/dev/tty.SLAB_USBtoUART",
            "/dev/cu.usbserial", "/dev/cu.wchusbserial", "/dev/cu.SLAB_USBtoUART",
        };
        for (const char* path : extraPaths) {
            if (detail::fileExists(path) && (!probeAvailability || probeAvailabilityPosix(path))) {
                PortInfo info;
                info.portName = path;
                info.description = "USB serial";
                info.isUsb = true;
                ports.push_back(std::move(info));
            }
        }
        return ports;
    }
#endif// ========================================================================
    // 生命周期辅助
    // ========================================================================

    void closeInternal() {
        // 调用者须持有 mutex_ 或处于析构路径
#if CSERIALPORT_PLATFORM_WINDOWS
        if (handle_ != INVALID_HANDLE_VALUE) {
            // 先取消所有未完成的 overlapped I/O，再关闭句柄
            CancelIoEx(handle_, nullptr);
            CloseHandle(handle_);
            handle_ = INVALID_HANDLE_VALUE;
        }
        if (readEvent_ != nullptr) {
            CloseHandle(readEvent_);
            readEvent_ = nullptr;
        }
        if (writeEvent_ != nullptr) {
            CloseHandle(writeEvent_);
            writeEvent_ = nullptr;
        }
        if (shutdownEvent_ != nullptr) {
            CloseHandle(shutdownEvent_);
            shutdownEvent_ = nullptr;
        }
#else
        if (fd_ >= 0) {
            if (termiosSaved_) {
                tcsetattr(fd_, TCSANOW, &originalTermios_);
                termiosSaved_ = false;
            }
            ::close(fd_);
            fd_ = -1;
        }
#endif
        pushback_.clear();
        isOpen_.store(false);
    }

    // ========================================================================
    // 配置应用
    // ========================================================================

    VoidResult applyConfigLocked(const SerialConfig& config) {
#if CSERIALPORT_PLATFORM_WINDOWS
        DCB dcb;
        std::memset(&dcb, 0, sizeof(dcb));
        dcb.DCBlength = sizeof(DCB);
        if (!GetCommState(handle_, &dcb)) {
            return VoidResult(ErrorCode::ConfigFailed, "Failed to read current port settings");
        }

        dcb.BaudRate = static_cast<DWORD>(config.getBaudRateValue());
        dcb.ByteSize = static_cast<BYTE>(config.dataBits);
        dcb.fBinary = TRUE;
        dcb.fParity = (config.parity != Parity::None);

        switch (config.stopBits) {
            case StopBits::One:     dcb.StopBits = ONESTOPBIT; break;
            case StopBits::OneHalf: dcb.StopBits = ONE5STOPBITS; break;
            case StopBits::Two:     dcb.StopBits = TWOSTOPBITS; break;
        }

        switch (config.parity) {
            case Parity::None:  dcb.Parity = NOPARITY; break;
            case Parity::Odd:   dcb.Parity = ODDPARITY; break;
            case Parity::Even:  dcb.Parity = EVENPARITY; break;
            case Parity::Mark:  dcb.Parity = MARKPARITY; break;
            case Parity::Space: dcb.Parity = SPACEPARITY; break;
        }

        switch (config.flowControl) {
            case FlowControl::None:
                dcb.fOutxCtsFlow = FALSE;
                dcb.fRtsControl = config.enableRTS ? RTS_CONTROL_ENABLE : RTS_CONTROL_DISABLE;
                dcb.fOutX = FALSE;
                dcb.fInX = FALSE;
                break;
            case FlowControl::Hardware:
                dcb.fOutxCtsFlow = TRUE;
                dcb.fRtsControl = RTS_CONTROL_HANDSHAKE;
                dcb.fOutX = FALSE;
                dcb.fInX = FALSE;
                break;
            case FlowControl::Software:
                dcb.fOutxCtsFlow = FALSE;
                dcb.fRtsControl = config.enableRTS ? RTS_CONTROL_ENABLE : RTS_CONTROL_DISABLE;
                dcb.fOutX = TRUE;
                dcb.fInX = TRUE;
                dcb.XonChar = 0x11;
                dcb.XoffChar = 0x13;
                dcb.XonLim = 2048;
                dcb.XoffLim = 2048;
                break;
        }

        // 控制 DTR 行为：enableDTR 为真则在打开时置位
        if (config.enableDTR) {
            dcb.fDtrControl = DTR_CONTROL_ENABLE;
        } else {
            dcb.fDtrControl = DTR_CONTROL_DISABLE;
        }

        if (!SetCommState(handle_, &dcb)) {
            return VoidResult(ErrorCode::ConfigFailed,
                              "Failed to apply port settings: " +
                                  detail::winErrorMessage(GetLastError()));
        }

        // 字符间超时决定 read() 的返回粒度；总超时由用户传入的 timeout 控制，
        // 因此这里把 ReadTotalTimeout* 置 0，仅保留内部 50ms 的收包间隔。
        const DWORD interval = config.readIntervalTimeout.count() > 0
                                   ? static_cast<DWORD>(config.readIntervalTimeout.count())
                                   : 50;
        COMMTIMEOUTS timeouts;
        std::memset(&timeouts, 0, sizeof(timeouts));
        timeouts.ReadIntervalTimeout = interval;
        timeouts.ReadTotalTimeoutMultiplier = 0;
        timeouts.ReadTotalTimeoutConstant = 0;
        timeouts.WriteTotalTimeoutMultiplier = 0;
        timeouts.WriteTotalTimeoutConstant = static_cast<DWORD>(
            std::max<int64_t>(config.writeTimeout.count(), 0));

        if (!SetCommTimeouts(handle_, &timeouts)) {
            return VoidResult(ErrorCode::ConfigFailed,
                              "Failed to apply port timeouts: " +
                                  detail::winErrorMessage(GetLastError()));
        }
#else
        struct termios tty;
        if (tcgetattr(fd_, &tty) != 0) {
            return VoidResult(ErrorCode::ConfigFailed,
                              "Failed to read terminal attributes: " +
                                  std::string(std::strerror(errno)));
        }

        const uint32_t baudValue = config.getBaudRateValue();
        speed_t speed = B0;
        const bool standardRate = detail::lookupSpeed(baudValue, speed);

        // 非标准波特率：先按平台能力尝试，失败再报错。
        // 该步骤必须在 tcsetattr 之前完成，否则会被随后的 TCSSANOW 覆盖。
        bool customApplied = false;
        if (!standardRate) {
#if CSERIALPORT_PLATFORM_LINUX
            if (!detail::linux_termios::setCustomBaudRate(fd_, baudValue)) {
                return VoidResult(ErrorCode::InvalidParameter,
                                  "Failed to set custom baud rate " +
                                      std::to_string(baudValue) +
                                      " (driver may not support it)");
            }
            customApplied = true;
#elif CSERIALPORT_PLATFORM_MACOS
            if (ioctl(fd_, IOSSIOSPEED, &baudValue) != 0) {
                return VoidResult(ErrorCode::InvalidParameter,
                                  "Failed to set custom baud rate " +
                                      std::to_string(baudValue));
            }
            customApplied = true;
#else
            return VoidResult(ErrorCode::InvalidParameter,
                              "Unsupported baud rate: " + std::to_string(baudValue));
#endif
        }

        if (!customApplied) {
            if (cfsetispeed(&tty, speed) != 0 || cfsetospeed(&tty, speed) != 0) {
                return VoidResult(ErrorCode::ConfigFailed, "Failed to set baud rate");
            }
        }

        tty.c_cflag &= ~CSIZE;
        switch (config.dataBits) {
            case DataBits::Five:  tty.c_cflag |= CS5; break;
            case DataBits::Six:   tty.c_cflag |= CS6; break;
            case DataBits::Seven: tty.c_cflag |= CS7; break;
            case DataBits::Eight: tty.c_cflag |= CS8; break;
        }

        if (config.stopBits == StopBits::Two) {
            tty.c_cflag |= CSTOPB;
        } else {
            tty.c_cflag &= ~CSTOPB;
        }

        switch (config.parity) {
            case Parity::Odd:
                tty.c_cflag |= PARENB;
                tty.c_cflag |= PARODD;
                break;
            case Parity::Even:
                tty.c_cflag |= PARENB;
                tty.c_cflag &= ~PARODD;
                break;
            default:
                tty.c_cflag &= ~PARENB;
                break;
        }

        switch (config.flowControl) {
            case FlowControl::None:
                tty.c_cflag &= ~CRTSCTS;
                tty.c_iflag &= ~(IXON | IXOFF | IXANY);
                break;
            case FlowControl::Hardware:
                tty.c_cflag |= CRTSCTS;
                tty.c_iflag &= ~(IXON | IXOFF | IXANY);
                break;
            case FlowControl::Software:
                tty.c_cflag &= ~CRTSCTS;
                tty.c_iflag |= (IXON | IXOFF);
                break;
        }

        // 原始模式：不做任何字符转换或行缓冲
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ECHOK | ISIG | IEXTEN);
        tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
        // 关闭流控输出字符转换
        tty.c_oflag &= ~OPOST;

        // VMIN=0 + VTIME=0 表示纯非阻塞，超时由 poll() 精确控制
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;

        if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
            return VoidResult(ErrorCode::ConfigFailed,
                              "Failed to apply terminal attributes: " +
                                  std::string(std::strerror(errno)));
        }

        // 清空残留数据，避免上一次会话的数据污染新的连接
        tcflush(fd_, TCIOFLUSH);

        if (!config.enableDTR) {
            int status = 0;
            if (ioctl(fd_, TIOCMGET, &status) == 0) {
                status &= ~TIOCM_DTR;
                ioctl(fd_, TIOCMSET, &status);
            }
        }
        if (config.flowControl != FlowControl::Hardware) {
            int status = 0;
            if (ioctl(fd_, TIOCMGET, &status) == 0) {
                status = config.enableRTS ? (status | TIOCM_RTS) : (status & ~TIOCM_RTS);
                ioctl(fd_, TIOCMSET, &status);
            }
        }
#endif
        return VoidResult();
    }

    // ========================================================================
    // 读取辅助
    // ========================================================================

    Result<ByteBuffer> readLocked(size_t maxBytes, Duration timeout) {
        if (!isOpen_.load()) {
            return Result<ByteBuffer>(ErrorCode::NotOpen, "Port is not open");
        }
        // 异步接收线程独占数据流：两者同时读会互相抢数据并竞争同一个 OVERLAPPED 事件
        if (receiving_.load(std::memory_order_acquire)) {
            return Result<ByteBuffer>(ErrorCode::Busy,
                "Synchronous read is not available while async receive is running; "
                "use the data callback instead");
        }
        if (maxBytes == 0) {
            return Result<ByteBuffer>(ByteBuffer{});
        }

        // readUntil/readLine 可能一次读入超过一行，剩余字节暂存在 pushback_ 中，
        // 否则这些字节会被静默丢弃（表现为连续 readLine 只有第一行成功）。
        // 这里返回的数据已经计入过统计，因此不再重复累加。
        if (!pushback_.empty()) {
            const size_t take = std::min(maxBytes, pushback_.size());
            ByteBuffer head(pushback_.begin(), pushback_.begin() + static_cast<std::ptrdiff_t>(take));
            pushback_.erase(pushback_.begin(), pushback_.begin() + static_cast<std::ptrdiff_t>(take));
            return Result<ByteBuffer>(std::move(head));
        }

#if CSERIALPORT_PLATFORM_WINDOWS
        ByteBuffer buffer(maxBytes);
        OVERLAPPED ov;
        std::memset(&ov, 0, sizeof(ov));
        ov.hEvent = readEvent_;
        ResetEvent(readEvent_);

        DWORD bytesRead = 0;
        BOOL started = ReadFile(handle_, buffer.data(), static_cast<DWORD>(maxBytes), &bytesRead, &ov);
        if (!started) {
            const DWORD error = GetLastError();
            if (error != ERROR_IO_PENDING) {
                statistics_.readErrors.fetch_add(1, std::memory_order_relaxed);
                return Result<ByteBuffer>(ErrorCode::ReadFailed,
                                          "ReadFile failed: " + detail::winErrorMessage(error));
            }

            const DWORD waitMs = static_cast<DWORD>(
                timeout.count() > 0 ? std::min<int64_t>(timeout.count(), 0xFFFFFFF0LL) : INFINITE);
            const DWORD waitResult = WaitForSingleObject(readEvent_, waitMs);
            if (waitResult == WAIT_TIMEOUT) {
                CancelIoEx(handle_, &ov);
                WaitForSingleObject(readEvent_, 100);
                GetOverlappedResult(handle_, &ov, &bytesRead, TRUE);
                return Result<ByteBuffer>(ErrorCode::Timeout, "Read timeout");
            }
            if (waitResult != WAIT_OBJECT_0) {
                CancelIoEx(handle_, &ov);
                statistics_.readErrors.fetch_add(1, std::memory_order_relaxed);
                return Result<ByteBuffer>(ErrorCode::ReadFailed, "Wait for read completion failed");
            }
            if (!GetOverlappedResult(handle_, &ov, &bytesRead, FALSE)) {
                const DWORD overlappedError = GetLastError();
                if (overlappedError == ERROR_OPERATION_ABORTED) {
                    return Result<ByteBuffer>(ErrorCode::Timeout, "Read canceled");
                }
                statistics_.readErrors.fetch_add(1, std::memory_order_relaxed);
                return Result<ByteBuffer>(ErrorCode::ReadFailed,
                                          "Overlapped read failed: " +
                                              detail::winErrorMessage(overlappedError));
            }
        } else {
            // 立即完成：仍要取回实际字节数
            if (!GetOverlappedResult(handle_, &ov, &bytesRead, FALSE)) {
                statistics_.readErrors.fetch_add(1, std::memory_order_relaxed);
                return Result<ByteBuffer>(ErrorCode::ReadFailed, "Failed to query read result");
            }
        }

        buffer.resize(bytesRead);
#else
        // 先 poll 等待可读，避免 read() 立刻返回 0 导致上层忙等
        const auto start = std::chrono::steady_clock::now();
        while (true) {
            struct pollfd descriptor;
            descriptor.fd = fd_;
            descriptor.events = POLLIN;
            descriptor.revents = 0;

            int waitMs = -1;
            if (timeout.count() > 0) {
                waitMs = static_cast<int>(
                    std::min<int64_t>(detail::remainingTime(start, timeout).count(), 0x7FFFFFFF));
            }

            const int rc = ::poll(&descriptor, 1, waitMs);
            if (rc < 0) {
                if (errno == EINTR) {
                    if (timeout.count() > 0 && detail::isExpired(start, timeout)) {
                        return Result<ByteBuffer>(ErrorCode::Timeout, "Read timeout");
                    }
                    continue;
                }
                statistics_.readErrors.fetch_add(1, std::memory_order_relaxed);
                return Result<ByteBuffer>(ErrorCode::ReadFailed,
                                          std::string("poll() failed: ") + std::strerror(errno));
            }
            if (rc == 0) {
                return Result<ByteBuffer>(ErrorCode::Timeout, "Read timeout");
            }
            if ((descriptor.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0 &&
                (descriptor.revents & POLLIN) == 0) {
                statistics_.readErrors.fetch_add(1, std::memory_order_relaxed);
                return Result<ByteBuffer>(ErrorCode::ReadFailed, "Port hangup detected");
            }
            break;
        }

        ByteBuffer buffer(maxBytes);
        const ssize_t bytesRead = ::read(fd_, buffer.data(), maxBytes);
        if (bytesRead < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                return Result<ByteBuffer>(ByteBuffer{});
            }
            statistics_.readErrors.fetch_add(1, std::memory_order_relaxed);
            return Result<ByteBuffer>(ErrorCode::ReadFailed,
                                      std::string("read() failed: ") + std::strerror(errno));
        }
        buffer.resize(static_cast<size_t>(bytesRead));
#endif

        if (!buffer.empty()) {
            statistics_.bytesReceived.fetch_add(buffer.size(), std::memory_order_relaxed);
            statistics_.updateLastActivity();
        }
        return Result<ByteBuffer>(std::move(buffer));
    }

    Result<ByteBuffer> readUntilLocked(Byte delimiter, size_t maxBytes, Duration timeout) {
        if (!isOpen_.load()) {
            return Result<ByteBuffer>(ErrorCode::NotOpen, "Port is not open");
        }
        if (maxBytes == 0) {
            return Result<ByteBuffer>(ByteBuffer{});
        }

        const auto start = std::chrono::steady_clock::now();
        const bool hasDeadline = timeout.count() > 0;

        ByteBuffer result;
        result.reserve(std::min(maxBytes, static_cast<size_t>(256)));

        while (result.size() < maxBytes) {
            if (hasDeadline && detail::isExpired(start, timeout) && !result.empty()) {
                break;
            }

            Duration slice = hasDeadline ? detail::remainingTime(start, timeout) : Duration(0);
            const size_t chunkSize = std::min(static_cast<size_t>(512), maxBytes - result.size());

            auto chunk = readLocked(chunkSize, slice);
            if (!chunk) {
                if (chunk.error() == ErrorCode::Timeout) {
                    if (!result.empty()) {
                        break;
                    }
                    return Result<ByteBuffer>(ErrorCode::Timeout, "Read until timeout");
                }
                if (!result.empty()) {
                    break;
                }
                return chunk;
            }

            auto& data = chunk.value();
            if (data.empty()) {
                if (hasDeadline && detail::isExpired(start, timeout)) {
                    break;
                }
                continue;
            }

            for (size_t i = 0; i < data.size(); ++i) {
                result.push_back(data[i]);
                if (data[i] == delimiter || result.size() >= maxBytes) {
                    // 本次 read 拉取到的后续字节属于下一帧，回推而不是丢弃
                    if (i + 1 < data.size()) {
                        pushback_.insert(pushback_.end(), data.begin() + static_cast<std::ptrdiff_t>(i + 1),
                                         data.end());
                    }
                    return Result<ByteBuffer>(std::move(result));
                }
            }
        }

        if (result.empty() && hasDeadline && detail::isExpired(start, timeout)) {
            return Result<ByteBuffer>(ErrorCode::Timeout, "Read until timeout");
        }
        return Result<ByteBuffer>(std::move(result));
    }

    // ========================================================================
    // 写入辅助
    // ========================================================================

    VoidResult writeOnceLocked(const Byte* data, size_t size, Duration timeout, size_t& written) {
        written = 0;

#if CSERIALPORT_PLATFORM_WINDOWS
        OVERLAPPED ov;
        std::memset(&ov, 0, sizeof(ov));
        ov.hEvent = writeEvent_;
        ResetEvent(writeEvent_);

        DWORD bytesWritten = 0;
        const BOOL started = WriteFile(handle_, data, static_cast<DWORD>(size), &bytesWritten, &ov);
        if (!started) {
            const DWORD error = GetLastError();
            if (error != ERROR_IO_PENDING) {
                statistics_.writeErrors.fetch_add(1, std::memory_order_relaxed);
                return VoidResult(ErrorCode::WriteFailed,
                                  "WriteFile failed: " + detail::winErrorMessage(error));
            }

            const DWORD waitMs = static_cast<DWORD>(
                timeout.count() > 0 ? std::min<int64_t>(timeout.count(), 0xFFFFFFF0LL) : INFINITE);
            const DWORD waitResult = WaitForSingleObject(writeEvent_, waitMs);
            if (waitResult == WAIT_TIMEOUT) {
                CancelIoEx(handle_, &ov);
                WaitForSingleObject(writeEvent_, 100);
                GetOverlappedResult(handle_, &ov, &bytesWritten, TRUE);
                written = bytesWritten;
                return bytesWritten > 0
                           ? VoidResult()
                           : VoidResult(ErrorCode::Timeout, "Write timeout");
            }
            if (waitResult != WAIT_OBJECT_0) {
                CancelIoEx(handle_, &ov);
                statistics_.writeErrors.fetch_add(1, std::memory_order_relaxed);
                return VoidResult(ErrorCode::WriteFailed, "Wait for write completion failed");
            }
            if (!GetOverlappedResult(handle_, &ov, &bytesWritten, FALSE)) {
                statistics_.writeErrors.fetch_add(1, std::memory_order_relaxed);
                return VoidResult(ErrorCode::WriteFailed, "Overlapped write failed");
            }
        } else if (!GetOverlappedResult(handle_, &ov, &bytesWritten, FALSE)) {
            statistics_.writeErrors.fetch_add(1, std::memory_order_relaxed);
            return VoidResult(ErrorCode::WriteFailed, "Failed to query write result");
        }

        written = bytesWritten;
#else
        const auto start = std::chrono::steady_clock::now();
        while (true) {
            struct pollfd descriptor;
            descriptor.fd = fd_;
            descriptor.events = POLLOUT;
            descriptor.revents = 0;

            int waitMs = -1;
            if (timeout.count() > 0) {
                const Duration remaining = detail::remainingTime(start, timeout);
                if (remaining.count() == 0) {
                    return VoidResult(ErrorCode::Timeout, "Write timeout");
                }
                waitMs = static_cast<int>(std::min<int64_t>(remaining.count(), 0x7FFFFFFF));
            }

            const int rc = ::poll(&descriptor, 1, waitMs);
            if (rc < 0) {
                if (errno == EINTR) {
                    continue;
                }
                statistics_.writeErrors.fetch_add(1, std::memory_order_relaxed);
                return VoidResult(ErrorCode::WriteFailed,
                                  std::string("poll() failed: ") + std::strerror(errno));
            }
            if (rc == 0) {
                return VoidResult(ErrorCode::Timeout, "Write timeout");
            }
            break;
        }

        const ssize_t bytesWritten = ::write(fd_, data, size);
        if (bytesWritten < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                return VoidResult(ErrorCode::Timeout, "Write would block");
            }
            statistics_.writeErrors.fetch_add(1, std::memory_order_relaxed);
            return VoidResult(ErrorCode::WriteFailed,
                              std::string("write() failed: ") + std::strerror(errno));
        }
        written = static_cast<size_t>(bytesWritten);
#endif
        return VoidResult();
    }

    // ========================================================================
    // 异步接收线程
    // ========================================================================

    void receiveLoop() {
        const size_t bufferSize = [this]() {
            const SerialConfig cfg = configUnlocked();
            return cfg.readBufferSize > 0 ? cfg.readBufferSize : static_cast<size_t>(4096);
        }();

        ByteBuffer buffer(bufferSize);
        ModemStatus lastStatus = queryModemStatusSafe();

        try {
            while (receiving_.load(std::memory_order_acquire)) {
                size_t bytesRead = 0;
                bool timedOut = false;

#if CSERIALPORT_PLATFORM_WINDOWS
                // 发出一次读请求后一直等到有数据或收到关闭信号。
                // 不要周期性 CancelIoEx：频繁取消/重发既浪费系统调用，
                // 也会在取消窗口内与驱动的新数据竞争。
                OVERLAPPED ov;
                std::memset(&ov, 0, sizeof(ov));
                ov.hEvent = readEvent_;
                ResetEvent(readEvent_);

                DWORD read = 0;
                BOOL started = ReadFile(handle_, buffer.data(), static_cast<DWORD>(buffer.size()),
                                        &read, &ov);
                if (!started) {
                    const DWORD error = GetLastError();
                    if (error != ERROR_IO_PENDING) {
                        notifyError(ErrorCode::ReadFailed,
                                    "ReadFile failed: " + detail::winErrorMessage(error));
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                        continue;
                    }

                    HANDLE events[2] = {shutdownEvent_, readEvent_};
                    const DWORD waitResult = WaitForMultipleObjects(2, events, FALSE, INFINITE);
                    if (waitResult == WAIT_OBJECT_0) {
                        CancelIoEx(handle_, &ov);
                        break;
                    }
                    if (waitResult != WAIT_OBJECT_0 + 1) {
                        CancelIoEx(handle_, &ov);
                        continue;
                    }
                    if (!GetOverlappedResult(handle_, &ov, &read, FALSE)) {
                        const DWORD overlappedError = GetLastError();
                        if (overlappedError == ERROR_OPERATION_ABORTED) {
                            continue;
                        }
                        notifyError(ErrorCode::ReadFailed,
                                    "Overlapped read failed: " +
                                        detail::winErrorMessage(overlappedError));
                        continue;
                    }
                } else if (!GetOverlappedResult(handle_, &ov, &read, FALSE)) {
                    notifyError(ErrorCode::ReadFailed, "Failed to query read result");
                    continue;
                }
                bytesRead = read;
#else
                struct pollfd descriptor;
                descriptor.fd = fd_;
                descriptor.events = POLLIN;
                descriptor.revents = 0;
                const int rc = ::poll(&descriptor, 1, 200);

                if (!receiving_.load(std::memory_order_acquire)) {
                    break;
                }
                if (rc < 0) {
                    if (errno == EINTR) {
                        continue;
                    }
                    statistics_.readErrors.fetch_add(1, std::memory_order_relaxed);
                    notifyError(ErrorCode::ReadFailed,
                                std::string("poll() failed: ") + std::strerror(errno));
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
                if (rc == 0) {
                    timedOut = true;
                } else if ((descriptor.revents & POLLIN) != 0) {
                    const ssize_t read = ::read(fd_, buffer.data(), buffer.size());
                    if (read > 0) {
                        bytesRead = static_cast<size_t>(read);
                    } else if (read == 0) {
                        notifyError(ErrorCode::ReadFailed, "Port closed unexpectedly");
                        break;
                    } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                        statistics_.readErrors.fetch_add(1, std::memory_order_relaxed);
                        notifyError(ErrorCode::ReadFailed,
                                    std::string("read() failed: ") + std::strerror(errno));
                        std::this_thread::sleep_for(std::chrono::milliseconds(20));
                        continue;
                    }
                } else if ((descriptor.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0) {
                    notifyError(ErrorCode::ReadFailed, "Port hangup detected");
                    break;
                }
#endif

                if (bytesRead > 0) {
                    statistics_.bytesReceived.fetch_add(bytesRead, std::memory_order_relaxed);
                    statistics_.updateLastActivity();
                    notifyData(buffer.data(), bytesRead);
                }

                // 控制线变化事件：每轮最多一次系统调用，顺带检测 CTS/DSR 抖动
                if (bytesRead > 0 || timedOut) {
                    checkModemLines(lastStatus);
                }
            }
        } catch (const std::exception& ex) {
            notifyError(ErrorCode::Unknown, std::string("Exception in receive loop: ") + ex.what());
        } catch (...) {
            notifyError(ErrorCode::Unknown, "Unknown exception in receive loop");
        }

        receiving_.store(false, std::memory_order_release);
    }

    ModemStatus queryModemStatusSafe() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isOpen_.load()) {
            return ModemStatus{};
        }
        ModemStatus status;
#if CSERIALPORT_PLATFORM_WINDOWS
        DWORD lines = 0;
        if (GetCommModemStatus(handle_, &lines)) {
            status.cts = (lines & MS_CTS_ON) != 0;
            status.dsr = (lines & MS_DSR_ON) != 0;
            status.cd = (lines & MS_RLSD_ON) != 0;
            status.ri = (lines & MS_RING_ON) != 0;
        }
#else
        int lines = 0;
        if (ioctl(fd_, TIOCMGET, &lines) == 0) {
            status.cts = (lines & TIOCM_CTS) != 0;
            status.dsr = (lines & TIOCM_DSR) != 0;
            status.cd = (lines & TIOCM_CD) != 0;
            status.ri = (lines & TIOCM_RI) != 0;
        }
#endif
        return status;
    }

    void checkModemLines(ModemStatus& lastStatus) {
        const ModemStatus current = queryModemStatusSafe();
        if (current.cts != lastStatus.cts) {
            notifyEvent(EventType::CtsChanged);
        }
        if (current.dsr != lastStatus.dsr) {
            notifyEvent(EventType::DsrChanged);
        }
        lastStatus = current;
    }

    void notifyData(const Byte* data, size_t size) {
        DataCallback dataCallback;
        {
            std::lock_guard<std::mutex> lock(callbackMutex_);
            dataCallback = dataCallback_;
        }
        if (dataCallback) {
            dataCallback(data, size);
        }
        notifyEvent(EventType::DataReceived);
    }

    void notifyEvent(EventType event) {
        EventCallback eventCallback;
        {
            std::lock_guard<std::mutex> lock(callbackMutex_);
            eventCallback = eventCallback_;
        }
        if (eventCallback) {
            eventCallback(event);
        }
    }

    void notifyError(ErrorCode code, const std::string& message) {
        ErrorCallback errorCallback;
        {
            std::lock_guard<std::mutex> lock(callbackMutex_);
            errorCallback = errorCallback_;
        }
        if (errorCallback) {
            errorCallback(code, message);
        }
        notifyEvent(EventType::Error);
    }

    // ========================================================================
    // 成员变量
    // ========================================================================

    std::string portName_;
    SerialConfig config_;
    std::atomic<bool> isOpen_{false};
    std::atomic<bool> receiving_{false};

    mutable std::mutex mutex_;         ///< 串行化所有设备 I/O
    mutable std::mutex metaMutex_;     ///< 保护 portName_ / config_
    mutable std::mutex callbackMutex_; ///< 保护回调
    mutable std::mutex lifecycleMutex_;///< 保护接收线程句柄

    PortStatistics statistics_;
    ByteBuffer pushback_;              ///< 已被上层语义切分但尚未消费的字节（受 mutex_ 保护）

    DataCallback dataCallback_;
    EventCallback eventCallback_;
    ErrorCallback errorCallback_;

    std::thread receiveThread_;

#if CSERIALPORT_PLATFORM_WINDOWS
    HANDLE handle_ = INVALID_HANDLE_VALUE;
    HANDLE readEvent_ = nullptr;
    HANDLE writeEvent_ = nullptr;
    HANDLE shutdownEvent_ = nullptr;
#else
    int fd_ = -1;
    bool termiosSaved_ = false;
    struct termios originalTermios_ {};
#endif
};// ============================================================================
// SerialPort 公共接口实现
// ============================================================================

SerialPort::SerialPort() : impl_(std::make_unique<Impl>()) {}

SerialPort::~SerialPort() = default;

SerialPort::SerialPort(SerialPort&& other) noexcept : impl_(std::move(other.impl_)) {}

SerialPort& SerialPort::operator=(SerialPort&& other) noexcept {
    if (this != &other) {
        impl_ = std::move(other.impl_);
    }
    return *this;
}

std::vector<PortInfo> SerialPort::enumerate(bool probeAvailability) {
    return Impl::enumerate(probeAvailability);
}

std::optional<PortInfo> SerialPort::portAt(size_t index, bool probeAvailability) {
    auto ports = enumerate(probeAvailability);
    if (index >= ports.size()) {
        return std::nullopt;
    }
    return ports[index];
}

bool SerialPort::exists(const std::string& portName) {
    return Impl::exists(portName);
}

std::optional<PortInfo> SerialPort::findByName(const std::string& portName) {
    if (portName.empty()) {
        return std::nullopt;
    }
    for (auto& info : enumerate(false)) {
        if (info.portName == portName) {
            return info;
        }
    }
    return std::nullopt;
}

std::optional<PortInfo> SerialPort::findByVidPid(uint16_t vid, uint16_t pid) {
    if (vid == 0 && pid == 0) {
        return std::nullopt;
    }
    for (auto& info : enumerate(false)) {
        const bool vidMatches = (vid == 0) || (info.vid == vid);
        const bool pidMatches = (pid == 0) || (info.pid == pid);
        if (vidMatches && pidMatches && info.isUsb) {
            return info;
        }
    }
    return std::nullopt;
}

VoidResult SerialPort::validateConfig(const SerialConfig& config) {
    if (config.getBaudRateValue() == 0) {
        return VoidResult(ErrorCode::InvalidParameter, "Baud rate must be greater than 0");
    }
    if (config.customBaudRate == 0 && config.baudRate == BaudRate::Custom) {
        return VoidResult(ErrorCode::InvalidParameter,
                          "BaudRate::Custom requires a non-zero customBaudRate");
    }
#if CSERIALPORT_PLATFORM_POSIX
    if (config.stopBits == StopBits::OneHalf) {
        return VoidResult(ErrorCode::InvalidParameter,
                          "1.5 stop bits is not supported on this platform");
    }
    if (config.parity == Parity::Mark || config.parity == Parity::Space) {
        return VoidResult(ErrorCode::InvalidParameter,
                          "Mark/Space parity is not supported on this platform");
    }
#endif
    const std::string message = config.validateMessage();
    if (!message.empty()) {
        return VoidResult(ErrorCode::InvalidParameter, message);
    }
    return VoidResult();
}

VoidResult SerialPort::open(const std::string& portName, const SerialConfig& config) {
    if (!impl_) {
        return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    }
    return impl_->open(portName, config);
}

VoidResult SerialPort::close() {
    if (!impl_) {
        return VoidResult();
    }
    return impl_->close();
}

bool SerialPort::isOpen() const noexcept {
    return impl_ != nullptr && impl_->isOpen();
}

SerialConfig SerialPort::config() const noexcept {
    return impl_ ? impl_->config() : SerialConfig{};
}

VoidResult SerialPort::setConfig(const SerialConfig& config) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->setConfig(config);
}

VoidResult SerialPort::setBaudRate(BaudRate baudRate) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    SerialConfig cfg = impl_->config();
    cfg.baudRate = baudRate;
    return impl_->setConfig(cfg);
}

VoidResult SerialPort::setDataBits(DataBits dataBits) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    SerialConfig cfg = impl_->config();
    cfg.dataBits = dataBits;
    return impl_->setConfig(cfg);
}

VoidResult SerialPort::setStopBits(StopBits stopBits) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    SerialConfig cfg = impl_->config();
    cfg.stopBits = stopBits;
    return impl_->setConfig(cfg);
}

VoidResult SerialPort::setParity(Parity parity) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    SerialConfig cfg = impl_->config();
    cfg.parity = parity;
    return impl_->setConfig(cfg);
}

VoidResult SerialPort::setFlowControl(FlowControl flowControl) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    SerialConfig cfg = impl_->config();
    cfg.flowControl = flowControl;
    return impl_->setConfig(cfg);
}

VoidResult SerialPort::setReadTimeout(Duration timeout) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    SerialConfig cfg = impl_->config();
    cfg.readTimeout = timeout;
    return impl_->setConfig(cfg);
}

VoidResult SerialPort::setWriteTimeout(Duration timeout) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    SerialConfig cfg = impl_->config();
    cfg.writeTimeout = timeout;
    return impl_->setConfig(cfg);
}

Result<ByteBuffer> SerialPort::read(size_t maxBytes, std::optional<Duration> timeout) {
    if (!impl_) return Result<ByteBuffer>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->read(maxBytes, timeout);
}

Result<ByteBuffer> SerialPort::readExact(size_t exactBytes, std::optional<Duration> timeout) {
    if (!impl_) return Result<ByteBuffer>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->readExact(exactBytes, timeout);
}

Result<ByteBuffer> SerialPort::readUntil(Byte delimiter, size_t maxBytes,
                                         std::optional<Duration> timeout) {
    if (!impl_) return Result<ByteBuffer>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->readUntil(delimiter, maxBytes, timeout);
}

Result<std::string> SerialPort::readLine(size_t maxBytes, std::optional<Duration> timeout) {
    if (!impl_) return Result<std::string>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->readLine(maxBytes, timeout);
}

Result<size_t> SerialPort::waitForData(Duration timeout) {
    if (!impl_) return Result<size_t>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->waitForData(timeout);
}

Result<size_t> SerialPort::write(const Byte* data, size_t size, std::optional<Duration> timeout) {
    if (!impl_) return Result<size_t>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->write(data, size, timeout);
}

Result<size_t> SerialPort::write(const ByteBuffer& data, std::optional<Duration> timeout) {
    if (!impl_) return Result<size_t>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->write(data, timeout);
}

Result<size_t> SerialPort::write(const std::string& str, std::optional<Duration> timeout) {
    if (!impl_) return Result<size_t>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->write(str, timeout);
}

Result<size_t> SerialPort::writeLine(const std::string& line, std::optional<Duration> timeout) {
    if (!impl_) return Result<size_t>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->writeLine(line, timeout);
}

VoidResult SerialPort::drain(Duration timeout) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->drain(timeout);
}

std::future<Result<ByteBuffer>> SerialPort::readAsync(size_t maxBytes) {
    if (!impl_) {
        std::promise<Result<ByteBuffer>> promise;
        promise.set_value(Result<ByteBuffer>(ErrorCode::NotOpen, "Port object has been moved from"));
        return promise.get_future();
    }
    return impl_->readAsync(maxBytes);
}

std::future<Result<size_t>> SerialPort::writeAsync(ByteBuffer data) {
    if (!impl_) {
        std::promise<Result<size_t>> promise;
        promise.set_value(Result<size_t>(ErrorCode::NotOpen, "Port object has been moved from"));
        return promise.get_future();
    }
    return impl_->writeAsync(std::move(data));
}

std::future<Result<size_t>> SerialPort::writeAsync(std::string str) {
    if (!impl_) {
        std::promise<Result<size_t>> promise;
        promise.set_value(Result<size_t>(ErrorCode::NotOpen, "Port object has been moved from"));
        return promise.get_future();
    }
    return impl_->writeAsync(std::move(str));
}

void SerialPort::setDataCallback(DataCallback callback) {
    if (impl_) impl_->setDataCallback(std::move(callback));
}

void SerialPort::setEventCallback(EventCallback callback) {
    if (impl_) impl_->setEventCallback(std::move(callback));
}

void SerialPort::setErrorCallback(ErrorCallback callback) {
    if (impl_) impl_->setErrorCallback(std::move(callback));
}

VoidResult SerialPort::startAsyncReceive() {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->startAsyncReceive();
}

void SerialPort::stopAsyncReceive() {
    if (impl_) impl_->stopAsyncReceive();
}

bool SerialPort::isAsyncReceiving() const noexcept {
    return impl_ != nullptr && impl_->isAsyncReceiving();
}

Result<size_t> SerialPort::available() const {
    if (!impl_) return Result<size_t>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->available();
}

VoidResult SerialPort::flushInput() {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->flushInput();
}

VoidResult SerialPort::flushOutput() {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->flushOutput();
}

VoidResult SerialPort::flush() {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->flush();
}

VoidResult SerialPort::setDTR(bool state) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->setDTR(state);
}

VoidResult SerialPort::setRTS(bool state) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->setRTS(state);
}

Result<bool> SerialPort::getCTS() const {
    if (!impl_) return Result<bool>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->getCTS();
}

Result<bool> SerialPort::getDSR() const {
    if (!impl_) return Result<bool>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->getDSR();
}

Result<bool> SerialPort::getCD() const {
    if (!impl_) return Result<bool>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->getCD();
}

Result<bool> SerialPort::getRI() const {
    if (!impl_) return Result<bool>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->getRI();
}

Result<ModemStatus> SerialPort::modemStatus() const {
    if (!impl_) return Result<ModemStatus>(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->modemStatus();
}

VoidResult SerialPort::sendBreak(Duration duration) {
    if (!impl_) return VoidResult(ErrorCode::NotOpen, "Port object has been moved from");
    return impl_->sendBreak(duration);
}

std::string SerialPort::portName() const noexcept {
    return impl_ ? impl_->portName() : std::string();
}

PortStatistics SerialPort::statistics() const noexcept {
    return impl_ ? impl_->statistics() : PortStatistics{};
}

void SerialPort::resetStatistics() noexcept {
    if (impl_) impl_->resetStatistics();
}

// ============================================================================
// PortWatcher 实现
// ============================================================================

class PortWatcher::Impl {
public:
    explicit Impl(Duration pollInterval)
        : pollInterval_(pollInterval.count() > 0 ? pollInterval : Duration(1000)) {}

    ~Impl() { stop(); }

    void setCallback(PortChangeCallback callback) {
        std::lock_guard<std::mutex> lock(mutex_);
        callback_ = std::move(callback);
    }

    VoidResult start() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_) {
            return VoidResult();
        }

        // 建立基线快照：只报告 start() 之后发生的变化
        if (!hasBaseline_) {
            baseline_ = SerialPort::enumerate(false);
            latest_ = baseline_;
            hasBaseline_ = true;
        }

        stopRequested_.store(false);
        running_ = true;
        try {
            thread_ = std::thread([this]() { run(); });
        } catch (const std::exception& ex) {
            running_ = false;
            return VoidResult(ErrorCode::Unknown,
                              std::string("Failed to start watcher thread: ") + ex.what());
        }
        return VoidResult();
    }

    void stop() {
        std::thread worker;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!running_ && !thread_.joinable()) {
                return;
            }
            stopRequested_.store(true);
            running_ = false;
            if (thread_.joinable() && thread_.get_id() != std::this_thread::get_id()) {
                worker = std::move(thread_);
            } else if (thread_.joinable()) {
                // 从回调中调用：不能 join 自身
                std::thread selfCleaning([thread = std::move(thread_)]() mutable {
                    if (thread.joinable()) {
                        thread.join();
                    }
                });
                selfCleaning.detach();
            }
        }
        condition_.notify_all();
        if (worker.joinable()) {
            worker.join();
        }
    }

    bool isRunning() const noexcept { return running_.load(); }

    std::vector<PortInfo> ports() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_;
    }

    Duration pollInterval() const noexcept { return pollInterval_; }

private:
    void run() {
        while (!stopRequested_.load(std::memory_order_acquire)) {
            {
                std::unique_lock<std::mutex> lock(mutex_);
                if (condition_.wait_for(lock, pollInterval_,
                                        [this]() { return stopRequested_.load(); })) {
                    break;
                }
            }

            std::vector<PortInfo> current = SerialPort::enumerate(false);

            std::vector<std::pair<PortChangeType, PortInfo>> pending;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                for (const auto& info : current) {
                    bool known = false;
                    for (const auto& old : baseline_) {
                        if (old.portName == info.portName) {
                            known = true;
                            break;
                        }
                    }
                    if (!known) {
                        pending.emplace_back(PortChangeType::Added, info);
                    }
                }
                for (const auto& old : baseline_) {
                    bool stillThere = false;
                    for (const auto& info : current) {
                        if (info.portName == old.portName) {
                            stillThere = true;
                            break;
                        }
                    }
                    if (!stillThere) {
                        pending.emplace_back(PortChangeType::Removed, old);
                    }
                }
                baseline_ = current;
                latest_ = current;
            }

            if (pending.empty()) {
                continue;
            }

            PortChangeCallback callback;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                callback = callback_;
            }
            if (!callback) {
                continue;
            }
            for (const auto& change : pending) {
                if (stopRequested_.load()) {
                    break;
                }
                try {
                    callback(change.first, change.second);
                } catch (...) {
                    // 用户回调异常不应终止监听线程
                }
            }
        }

        running_.store(false);
    }

    Duration pollInterval_;
    mutable std::mutex mutex_;
    std::condition_variable condition_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stopRequested_{false};
    bool hasBaseline_ = false;
    std::vector<PortInfo> baseline_;
    std::vector<PortInfo> latest_;
    PortChangeCallback callback_;
    std::thread thread_;
};

PortWatcher::PortWatcher(Duration pollInterval)
    : impl_(std::make_unique<Impl>(pollInterval)) {}

PortWatcher::~PortWatcher() = default;

void PortWatcher::setCallback(PortChangeCallback callback) {
    impl_->setCallback(std::move(callback));
}

VoidResult PortWatcher::start() { return impl_->start(); }

void PortWatcher::stop() { impl_->stop(); }

bool PortWatcher::isRunning() const noexcept { return impl_->isRunning(); }

std::vector<PortInfo> PortWatcher::ports() const { return impl_->ports(); }

Duration PortWatcher::pollInterval() const noexcept { return impl_->pollInterval(); }

} // namespace csp