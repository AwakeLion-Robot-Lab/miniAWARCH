#define ELOG_ASYNC_OUTPUT_ENABLE 0
#define ELOG_BUF_OUTPUT_ENABLE 0
#define ELOG_LINE_BUF_SIZE 128
#define ELOG_FILTER_TAG_MAX_LEN 10
#define ELOG_FILTER_KW_MAX_LEN 16
#define ELOG_FILTER_TAG_LVL_MAX_NUM 3
#define ELOG_OUTPUT_LVL 3

#include "../include/miniawarch/utils/logger.hpp"
#include "logger_test_support.hpp"

namespace {

void lifecycle_gates_output()
{
    logger_test::stdout_capture capture;
    CHECK_EQ(elog_init(), ELOG_NO_ERR);
    elog_set_text_color_enabled(false);
    elog_set_fmt(ELOG_LVL_INFO, ELOG_FMT_LVL | ELOG_FMT_TAG);
    elog_i("motor", "before");
    elog_start();
    elog_i("motor", "rpm=%d", 42);
    elog_stop();
    elog_deinit();
    CHECK_EQ(capture.finish(), std::string("I/motor rpm=42\n"));
}

} // namespace

int main()
{
    lifecycle_gates_output();
    return logger_test::failures == 0 ? 0 : 1;
}
