/*
 * This file is part of the EasyLogger Library.
 *
 * Copyright (c) 2015-2019, Armink, <armink.ztl@gmail.com>
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the
 * 'Software'), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish,
 * distribute, sublicense, and/or sell copies of the Software, and to
 * permit persons to whom the Software is furnished to do so, subject to
 * the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED 'AS IS', WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
 * CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
 * SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * Function: It is an head file for this library. You can see all be called functions.
 * Created on: 2015-04-28
 */

#ifndef LOGGER_HPP
#define LOGGER_HPP

#include <array>
#include <cerrno>
#include <cstdbool>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <pthread.h>
#include <string_view>
#include <unistd.h>

#define ELOG_LVL_ASSERT 0
#define ELOG_LVL_ERROR 1
#define ELOG_LVL_WARN 2
#define ELOG_LVL_INFO 3
#define ELOG_LVL_DEBUG 4
#define ELOG_LVL_VERBOSE 5

#ifndef ELOG_OUTPUT_LVL
    #define ELOG_OUTPUT_LVL ELOG_LVL_VERBOSE
#endif

#ifndef ELOG_LINE_BUF_SIZE
    #define ELOG_LINE_BUF_SIZE 1024
#endif

#ifndef ELOG_ASYNC_OUTPUT_ENABLE
    #define ELOG_ASYNC_OUTPUT_ENABLE 1
#endif

#ifndef ELOG_BUF_OUTPUT_ENABLE
    #define ELOG_BUF_OUTPUT_ENABLE 0
#endif

static_assert(ELOG_LINE_BUF_SIZE >= 16, "ELOG_LINE_BUF_SIZE must be at least 16 bytes");

enum ElogErrCode : int
{
    ELOG_NO_ERR = 0,
    ELOG_ERR_PTHREAD = 1,
    ELOG_ERR_INVALID_ARGUMENT = 2,
};

enum ElogFmtIndex : std::uint32_t
{
    ELOG_FMT_LVL = 1U << 0U,
    ELOG_FMT_TAG = 1U << 1U,
    ELOG_FMT_TIME = 1U << 2U,
    ELOG_FMT_P_INFO = 1U << 3U,
    ELOG_FMT_T_INFO = 1U << 4U,
    ELOG_FMT_DIR = 1U << 5U,
    ELOG_FMT_FUNC = 1U << 6U,
    ELOG_FMT_LINE = 1U << 7U,
};

namespace miniawarch::logger_detail {

struct logger_state
{
    pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
    pthread_mutex_t output_mutex = PTHREAD_MUTEX_INITIALIZER;
    bool initialized = false;
    bool output_enabled = false;
    bool text_color_enabled = true;
    std::array<std::uint32_t, ELOG_LVL_VERBOSE + 1> format_masks{};
};

inline logger_state state;

inline constexpr std::array<char, ELOG_LVL_VERBOSE + 1> level_labels = {
    'A', 'E', 'W', 'I', 'D', 'V'};

inline void write_all(const int fd, const char* data, std::size_t size) noexcept
{
    while (size > 0)
    {
        const ssize_t written = ::write(fd, data, size);
        if (written > 0)
        {
            data += written;
            size -= static_cast<std::size_t>(written);
            continue;
        }
        if (written < 0 && errno == EINTR)
        {
            continue;
        }
        break;
    }
}

inline void terminal_write(const char* data, const std::size_t size) noexcept
{
    pthread_mutex_lock(&state.output_mutex);
    write_all(STDOUT_FILENO, data, size);
    pthread_mutex_unlock(&state.output_mutex);
}

inline std::size_t append_text(char* buffer,
                               const std::size_t capacity,
                               std::size_t position,
                               const std::string_view text) noexcept
{
    if (position >= capacity)
    {
        return position;
    }
    const std::size_t count =
        text.size() < capacity - position ? text.size() : capacity - position;
    std::memcpy(buffer + position, text.data(), count);
    return position + count;
}

} // namespace miniawarch::logger_detail

inline ElogErrCode elog_init() noexcept
{
    auto& state = miniawarch::logger_detail::state;
    pthread_mutex_lock(&state.mutex);
    if (!state.initialized)
    {
        state.initialized = true;
        state.output_enabled = false;
        state.text_color_enabled = true;
        state.format_masks.fill(0U);
    }
    pthread_mutex_unlock(&state.mutex);
    return ELOG_NO_ERR;
}

inline void elog_start() noexcept
{
    auto& state = miniawarch::logger_detail::state;
    pthread_mutex_lock(&state.mutex);
    if (state.initialized)
    {
        state.output_enabled = true;
    }
    pthread_mutex_unlock(&state.mutex);
}

inline void elog_flush() noexcept {}

inline void elog_stop() noexcept
{
    auto& state = miniawarch::logger_detail::state;
    pthread_mutex_lock(&state.mutex);
    state.output_enabled = false;
    pthread_mutex_unlock(&state.mutex);
    elog_flush();
}

inline void elog_deinit() noexcept
{
    auto& state = miniawarch::logger_detail::state;
    elog_stop();
    pthread_mutex_lock(&state.mutex);
    state.initialized = false;
    pthread_mutex_unlock(&state.mutex);
}

inline void elog_set_text_color_enabled(const bool enabled) noexcept
{
    auto& state = miniawarch::logger_detail::state;
    pthread_mutex_lock(&state.mutex);
    state.text_color_enabled = enabled;
    pthread_mutex_unlock(&state.mutex);
}

inline void elog_set_fmt(const std::uint8_t level, const std::uint32_t format_mask) noexcept
{
    if (level > ELOG_LVL_VERBOSE)
    {
        return;
    }
    auto& state = miniawarch::logger_detail::state;
    pthread_mutex_lock(&state.mutex);
    state.format_masks[level] = format_mask;
    pthread_mutex_unlock(&state.mutex);
}

inline void elog_output(const std::uint8_t level,
                        const char* tag,
                        const char* file,
                        const char* function,
                        const long line,
                        const char* format,
                        ...) noexcept
{
    (void)file;
    (void)function;
    (void)line;
    if (level > ELOG_LVL_VERBOSE || format == nullptr)
    {
        return;
    }

    auto& state = miniawarch::logger_detail::state;
    pthread_mutex_lock(&state.mutex);
    const bool enabled = state.initialized && state.output_enabled;
    const std::uint32_t format_mask = state.format_masks[level];
    pthread_mutex_unlock(&state.mutex);
    if (!enabled)
    {
        return;
    }

    std::array<char, ELOG_LINE_BUF_SIZE> output{};
    std::size_t size = 0;
    const std::size_t content_capacity = output.size() - 1U;
    if ((format_mask & ELOG_FMT_LVL) != 0U)
    {
        output[size++] = miniawarch::logger_detail::level_labels[level];
        output[size++] = '/';
    }
    if ((format_mask & ELOG_FMT_TAG) != 0U)
    {
        const std::string_view safe_tag = tag == nullptr ? std::string_view{} : tag;
        size = miniawarch::logger_detail::append_text(
            output.data(), content_capacity, size, safe_tag);
        if (size < content_capacity)
        {
            output[size++] = ' ';
        }
    }

    va_list args;
    va_start(args, format);
    if (size < content_capacity)
    {
        const int result =
            std::vsnprintf(output.data() + size, content_capacity - size + 1U, format, args);
        if (result > 0)
        {
            const std::size_t available = content_capacity - size;
            const std::size_t formatted = static_cast<std::size_t>(result);
            size += formatted < available ? formatted : available;
        }
    }
    va_end(args);

    output[size++] = '\n';
    miniawarch::logger_detail::terminal_write(output.data(), size);
}

#if ELOG_OUTPUT_LVL >= ELOG_LVL_INFO
    #define elog_i(tag, ...)                                                                    \
        elog_output(ELOG_LVL_INFO, (tag), __FILE__, __func__, __LINE__, __VA_ARGS__)
#else
    #define elog_i(tag, ...) ((void)0)
#endif

#endif //! LOGGER_HPP
