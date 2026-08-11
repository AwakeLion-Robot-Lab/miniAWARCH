#ifndef MINIAWARCH_TEST_LOGGER_TEST_SUPPORT_HPP
#define MINIAWARCH_TEST_LOGGER_TEST_SUPPORT_HPP

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <string>
#include <string_view>
#include <unistd.h>

namespace logger_test {

class stdout_capture {
public:
    stdout_capture()
    {
        if (::pipe(pipe_fds_) != 0)
        {
            std::perror("pipe");
            std::abort();
        }
        saved_stdout_ = ::dup(STDOUT_FILENO);
        if (saved_stdout_ < 0 || ::dup2(pipe_fds_[1], STDOUT_FILENO) < 0)
        {
            std::perror("dup2");
            std::abort();
        }
        ::close(pipe_fds_[1]);
        pipe_fds_[1] = -1;
        const int flags = ::fcntl(pipe_fds_[0], F_GETFL, 0);
        if (flags < 0 || ::fcntl(pipe_fds_[0], F_SETFL, flags | O_NONBLOCK) < 0)
        {
            std::perror("fcntl");
            std::abort();
        }
    }

    stdout_capture(const stdout_capture&) = delete;
    stdout_capture& operator=(const stdout_capture&) = delete;

    ~stdout_capture()
    {
        restore();
        if (pipe_fds_[0] >= 0)
        {
            ::close(pipe_fds_[0]);
        }
    }

    [[nodiscard]] std::string read_available()
    {
        std::string output;
        char buffer[256];
        for (;;)
        {
            const ssize_t count = ::read(pipe_fds_[0], buffer, sizeof(buffer));
            if (count > 0)
            {
                output.append(buffer, static_cast<std::size_t>(count));
                continue;
            }
            if (count < 0 && errno == EINTR)
            {
                continue;
            }
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            {
                break;
            }
            break;
        }
        return output;
    }

    [[nodiscard]] std::string finish()
    {
        restore();
        return read_available();
    }

private:
    void restore()
    {
        if (saved_stdout_ < 0)
        {
            return;
        }
        std::fflush(stdout);
        if (::dup2(saved_stdout_, STDOUT_FILENO) < 0)
        {
            std::perror("restore stdout");
            std::abort();
        }
        ::close(saved_stdout_);
        saved_stdout_ = -1;
    }

    int pipe_fds_[2] = {-1, -1};
    int saved_stdout_ = -1;
};

inline int failures = 0;

inline void check_equal(std::string_view actual,
                        std::string_view expected,
                        const char* expression,
                        int line)
{
    if (actual == expected)
    {
        return;
    }
    std::fprintf(stderr,
                 "line %d: %s\nexpected: [%.*s]\nactual:   [%.*s]\n",
                 line,
                 expression,
                 static_cast<int>(expected.size()),
                 expected.data(),
                 static_cast<int>(actual.size()),
                 actual.data());
    ++failures;
}

template<typename Actual, typename Expected>
void check_value_equal(const Actual& actual,
                       const Expected& expected,
                       const char* expression,
                       int line)
{
    if (actual == expected)
    {
        return;
    }
    std::fprintf(stderr, "line %d: %s\n", line, expression);
    ++failures;
}

} // namespace logger_test

#define CHECK_EQ(actual, expected)                                                                \
    ::logger_test::check_value_equal((actual), (expected), #actual " == " #expected, __LINE__)

#endif // MINIAWARCH_TEST_LOGGER_TEST_SUPPORT_HPP
