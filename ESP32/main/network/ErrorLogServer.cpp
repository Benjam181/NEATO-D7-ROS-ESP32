#include "ErrorLogServer.h"

#include <atomic>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_log_write.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "lwip/sockets.h"

namespace network {

namespace {
constexpr char TAG[] = "error_log_server";
constexpr uint16_t ERROR_LOG_PORT = 8892;
constexpr UBaseType_t ERROR_QUEUE_LENGTH = 16;
constexpr size_t LOG_LINE_SIZE = 256;

struct ErrorLogEntry {
    size_t length;
    char text[LOG_LINE_SIZE];
};

QueueHandle_t error_log_queue = nullptr;
vprintf_like_t previous_vprintf = nullptr;
std::atomic<uint32_t> dropped_error_count{0};

#if CONFIG_LOG_VERSION != 1
bool collecting_error_line = false;
size_t pending_line_length = 0;
char pending_line[LOG_LINE_SIZE];
#endif

bool starts_with_error_level(const char *text)
{
    const char *level = text;
    while (*level == '\033') {
        ++level;
        if (*level != '[') {
            return false;
        }
        while (*level != '\0' && *level != 'm') {
            ++level;
        }
        if (*level == 'm') {
            ++level;
        }
    }
    return (level[0] == 'E' && level[1] == ' ') || (level[0] == 'W' && level[1] == ' ');
}

void enqueue_error(const char *text, size_t length)
{
    if (error_log_queue == nullptr || length == 0) {
        return;
    }

    ErrorLogEntry entry{};
    const size_t copy_length =
        length < sizeof(entry.text) ? length : sizeof(entry.text) - 1;
    std::memcpy(entry.text, text, copy_length);
    entry.length = copy_length;

    if (length >= sizeof(entry.text)) {
        constexpr char suffix[] = " [truncated]\n";
        constexpr size_t suffix_length = sizeof(suffix) - 1;
        const size_t start = sizeof(entry.text) - 1 - suffix_length;
        std::memcpy(entry.text + start, suffix, suffix_length);
        entry.length = sizeof(entry.text) - 1;
    }
    entry.text[entry.length] = '\0';

    if (xQueueSend(error_log_queue, &entry, 0) != pdTRUE) {
        dropped_error_count.fetch_add(1, std::memory_order_relaxed);
    }
}

#if CONFIG_LOG_VERSION != 1
void capture_log_fragment(const char *text, size_t length)
{
    if (starts_with_error_level(text)) {
        collecting_error_line = true;
        pending_line_length = 0;
    }
    if (!collecting_error_line) {
        return;
    }

    const size_t available = sizeof(pending_line) - pending_line_length;
    const size_t copy_length = length < available ? length : available;
    std::memcpy(pending_line + pending_line_length, text, copy_length);
    pending_line_length += copy_length;

    if (std::memchr(text, '\n', length) != nullptr ||
        pending_line_length == sizeof(pending_line)) {
        enqueue_error(pending_line, pending_line_length);
        collecting_error_line = false;
        pending_line_length = 0;
    }
}
#endif

int forwarding_vprintf(const char *format, va_list args)
{
    va_list console_args;
    va_copy(console_args, args);
    const int console_result = previous_vprintf != nullptr
                                   ? previous_vprintf(format, console_args)
                                   : std::vprintf(format, console_args);
    va_end(console_args);

    char formatted[LOG_LINE_SIZE];
    va_list queue_args;
    va_copy(queue_args, args);
    const int formatted_length =
        std::vsnprintf(formatted, sizeof(formatted), format, queue_args);
    va_end(queue_args);

    if (formatted_length <= 0) {
        return console_result;
    }

    const size_t length = static_cast<size_t>(formatted_length) < sizeof(formatted)
                              ? static_cast<size_t>(formatted_length)
                              : sizeof(formatted) - 1;
#if CONFIG_LOG_VERSION == 1
    if (starts_with_error_level(formatted)) {
        enqueue_error(formatted, length);
    }
#else
    capture_log_fragment(formatted, length);
#endif
    return console_result;
}
}

ErrorLogServer::ErrorLogServer()
    : TcpServer(TAG, ERROR_LOG_PORT, 4096)
{
}

esp_err_t ErrorLogServer::initialize()
{
    if (error_log_queue != nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    error_log_queue = xQueueCreate(ERROR_QUEUE_LENGTH, sizeof(ErrorLogEntry));
    if (error_log_queue == nullptr) {
        ESP_LOGE(TAG, "Unable to create the error log queue");
        return ESP_ERR_NO_MEM;
    }

    previous_vprintf = esp_log_set_vprintf(forwarding_vprintf);
    return ESP_OK;
}

esp_err_t ErrorLogServer::start()
{
    if (error_log_queue == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    return TcpServer::start();
}

void ErrorLogServer::handle_client(int client_socket)
{
    ErrorLogEntry entry{};
    char receive_buffer[32];

    while (true) {
        const ssize_t received = recv(client_socket, receive_buffer,
                                      sizeof(receive_buffer), MSG_DONTWAIT);
        if (received == 0) {
            return;
        }
        if (received < 0 && errno != EAGAIN &&
            errno != EWOULDBLOCK && errno != EINTR) {
            ESP_LOGW(TAG, "Error log client receive failed: %s", std::strerror(errno));
            return;
        }

        if (xQueueReceive(error_log_queue, &entry, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }

        const uint32_t dropped =
            dropped_error_count.exchange(0, std::memory_order_relaxed);
        if (dropped > 0) {
            char dropped_message[80];
            const int length = std::snprintf(
                dropped_message, sizeof(dropped_message),
                "[error-log] Dropped %lu queued error message(s)\n",
                static_cast<unsigned long>(dropped));
            if (length > 0 &&
                !send_all(client_socket, dropped_message,
                          static_cast<size_t>(length))) {
                return;
            }
        }

        if (!send_all(client_socket, entry.text, entry.length)) {
            return;
        }
    }
}

}
