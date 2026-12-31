// Copyright 2026 siyiovo
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//    http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MINIAWARCH__MINIAWARCH_HPP
#define MINIAWARCH__MINIAWARCH_HPP

// miniAWARCH OSAL
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/thread.hpp"
#include "miniawarch/osal/time.hpp"

// miniAWARCH HAL
#include "miniawarch/hal/gpio.hpp"
#include "miniawarch/hal/pwm.hpp"
#include "miniawarch/hal/spi.hpp"
#include "miniawarch/hal/uart.hpp"

// miniAWARCH Utilities
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/crc.hpp"
#include "miniawarch/utils/logger.hpp"
#include "miniawarch/utils/mempool.hpp"
#include "miniawarch/utils/mpmc_queue.hpp"
#include "miniawarch/utils/packet_buffer.hpp"
#include "miniawarch/utils/param.hpp"
#include "miniawarch/utils/seqlock.hpp"
#include "miniawarch/utils/spsc_queue.hpp"
#include "miniawarch/utils/tf_traits.hpp"
#include "miniawarch/utils/urdf_parser.hpp"
#include "miniawarch/utils/urdf_tf.hpp"
#include "miniawarch/utils/yaml_parser.hpp"

// miniAWARCH Communication (Core & Shared-Memory IPC)
#include "miniawarch/comm/base_publisher.hpp"
#include "miniawarch/comm/base_subscriber.hpp"
#include "miniawarch/comm/base_synchronizer.hpp"
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"
#include "miniawarch/comm/ipc/service.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/comm/tf.hpp"

// miniAWARCH Communication (Remote Zenoh-Pico)
#if defined(ZENOH_LINUX) && __has_include(<zenoh-pico.h>)
    #include "miniawarch/comm/web/zenoh_publisher.hpp"
    #include "miniawarch/comm/web/zenoh_session.hpp"
    #include "miniawarch/comm/web/zenoh_subscriber.hpp"
#endif

// miniAWARCH Core
#include "miniawarch/core/executor.hpp"
#include "miniawarch/core/lifecycle.hpp"
#include "miniawarch/core/node.hpp"
#include "miniawarch/core/rt_node.hpp"

#endif //! MINIAWARCH__MINIAWARCH_HPP
