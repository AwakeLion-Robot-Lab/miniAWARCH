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

#ifndef IMPL__CORE__NODE_IMPL_HPP
#define IMPL__CORE__NODE_IMPL_HPP

// C++ standard library
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/core/node.hpp"

namespace mar {
namespace core {
    namespace details {
        [[nodiscard]] inline constexpr bool mapCommandToTransition(
            LifecycleCommand command,
            LifecycleTransition& out_transition
        ) noexcept
        {
            switch (command)
            {
                case LifecycleCommand::Initialize:
                    out_transition = LifecycleTransition::Initialize;
                    return true;
                case LifecycleCommand::Start:
                    out_transition = LifecycleTransition::Start;
                    return true;
                case LifecycleCommand::Stop:
                    out_transition = LifecycleTransition::Stop;
                    return true;
                case LifecycleCommand::Recover:
                    out_transition = LifecycleTransition::Recover;
                    return true;
                case LifecycleCommand::Fault:
                    out_transition = LifecycleTransition::Fault;
                    return true;
                case LifecycleCommand::Shutdown:
                    out_transition = LifecycleTransition::Shutdown;
                    return true;
                default:
                    return false;
            }
        }
    } // namespace details

    constexpr std::string_view toString(LifecycleCommand command) noexcept
    {
        switch (command)
        {
            case LifecycleCommand::GetState:
                return "GetState";
            case LifecycleCommand::Initialize:
                return "Initialize";
            case LifecycleCommand::Start:
                return "Start";
            case LifecycleCommand::Stop:
                return "Stop";
            case LifecycleCommand::Recover:
                return "Recover";
            case LifecycleCommand::Fault:
                return "Fault";
            case LifecycleCommand::Shutdown:
                return "Shutdown";
            default:
                return "Unknown";
        }
    }

    inline Node::Node(std::string_view name, NodeOption opt):
        Node(name, Lifecycle::Callbacks {}, TickCallback {}, std::move(opt))
    {}

    inline Node::Node(
        std::string_view name,
        Lifecycle::Callbacks callbacks,
        TickCallback on_tick,
        NodeOption opt
    ):
        logger_(opt.logger),
        lifecycle_(comm::layout::validateTopicPath(name, "Node: name"), makeLifecycleBridge()),
        config_(std::move(opt.config)),
        user_callbacks_(std::move(callbacks)),
        user_tick_(std::move(on_tick))
    {
        initLifecycleService(opt);
    }

    inline Lifecycle::Callbacks Node::makeLifecycleBridge()
    {
        Lifecycle::Callbacks bridge {};
        bridge.on_init = [this]() {
            if (!onInit())
            {
                return false;
            }
            return onAfterInit();
        };
        bridge.on_start = [this]() {
            return onStart();
        };
        bridge.on_stop = [this]() {
            onBeforeStop();
            onStop();
        };
        bridge.on_shutdown = [this]() {
            onBeforeShutdown();
            onShutdown();
        };
        bridge.on_error = [this](LifecycleState prev_state) {
            onBeforeError(prev_state);
            std::exception_ptr safe_ex {};
            try
            {
                enterSafeState();
            } catch (...)
            {
                safe_ex = std::current_exception();
            }
            onError(prev_state);
            if (safe_ex != nullptr)
            {
                std::rethrow_exception(safe_ex);
            }
        };
        bridge.on_recover = [this]() {
            return onRecover();
        };
        bridge.on_transition = [this](const TransitionResult& result) {
            onAfterTransition(result);
            onTransition(result);
        };
        return bridge;
    }

    inline void Node::initLifecycleService(const NodeOption& opt)
    {
        if (!opt.enable_lifecycle_service)
        {
            return;
        }
        const std::string service_name = opt.lifecycle_service_name.empty()
            ? resolveName(LifecycleService::kName)
            : opt.lifecycle_service_name;
        lifecycle_service_ = std::make_unique<comm::ipc::ServiceServer<LifecycleService>>(
            service_name,
            opt.lifecycle_service_option
        );
        lifecycle_service_->setHandler([this](const LifecycleServiceRequest& req) {
            return handleLifecycleRequest(req);
        });
    }

    inline comm::ipc::ServiceResult<LifecycleServiceResponse>
    Node::handleLifecycleRequest(const LifecycleServiceRequest& req)
    {
        if (req.command == LifecycleCommand::GetState)
        {
            return comm::ipc::ServiceResult<LifecycleServiceResponse>::ok(
                LifecycleServiceResponse {
                    getSnapshot(),
                    TransitionStatus::Succeeded,
                    isSafeState(),
                    {},
                }
            );
        }

        LifecycleTransition trans = LifecycleTransition::None;
        if (!details::mapCommandToTransition(req.command, trans))
        {
            return comm::ipc::ServiceResult<LifecycleServiceResponse>::fail(
                comm::ipc::ServiceError::ServiceFailed,
                "unknown lifecycle command"
            );
        }

        const TransitionResult res = transition(trans);
        return comm::ipc::ServiceResult<LifecycleServiceResponse>::ok(
            LifecycleServiceResponse { getSnapshot(), res.status, isSafeState(), {} }
        );
    }

    inline TransitionResult Node::transition(LifecycleTransition trans)
    {
        return lifecycle_.transition(trans);
    }

    inline TransitionResult Node::tryTransition(LifecycleTransition trans)
    {
        return lifecycle_.tryTransition(trans);
    }

    inline TransitionResult Node::initialize()
    {
        return lifecycle_.initialize();
    }

    inline TransitionResult Node::start()
    {
        return lifecycle_.start();
    }

    inline TransitionResult Node::stop()
    {
        return lifecycle_.stop();
    }

    inline TransitionResult Node::recover()
    {
        return lifecycle_.recover();
    }

    inline TransitionResult Node::fault()
    {
        return lifecycle_.fault();
    }

    inline TransitionResult Node::shutdown()
    {
        return lifecycle_.shutdown();
    }

    inline std::string_view Node::getName() const noexcept
    {
        return lifecycle_.getName();
    }

    inline const Lifecycle& Node::getLifecycle() const noexcept
    {
        return lifecycle_;
    }

    inline LifecycleSnapshot Node::getSnapshot() const noexcept
    {
        return lifecycle_.getSnapshot();
    }

    inline LifecycleState Node::getState() const noexcept
    {
        return lifecycle_.getState();
    }

    inline LifecycleTransition Node::getTransState() const noexcept
    {
        return lifecycle_.getTransState();
    }

    inline bool Node::isRunning() const noexcept
    {
        return lifecycle_.isRunning();
    }

    inline bool Node::isTransitioning() const noexcept
    {
        return lifecycle_.isTransitioning();
    }

    inline bool Node::isInitialized() const noexcept
    {
        return lifecycle_.isInitialized();
    }

    inline bool Node::isFaulted() const noexcept
    {
        return lifecycle_.isFaulted();
    }

    inline bool Node::isFinished() const noexcept
    {
        return lifecycle_.isFinished();
    }

    inline std::uint64_t Node::getEpoch() const noexcept
    {
        return lifecycle_.getEpoch();
    }

    inline std::uint64_t Node::getTransitionCount() const noexcept
    {
        return lifecycle_.getTransitionCount();
    }

    inline std::uint64_t Node::getErrorCount() const noexcept
    {
        return lifecycle_.getErrorCount();
    }

    inline bool Node::isSafeState() const noexcept
    {
        return true;
    }

    inline bool Node::isSelfDriven() const noexcept
    {
        return false;
    }

    inline bool Node::step(const osal::TickInfo& info) noexcept
    {
        if (!isRunning())
        {
            return false;
        }

        const osal::MonotonicTimePoint start_tp = osal::MonotonicTimePoint::now();
        try
        {
            tick(info);
        } catch (const std::exception& ex)
        {
            log(utils::LogLevel::level::ERROR, ex.what());
            (void)fault();
            return false;
        } catch (...)
        {
            log(utils::LogLevel::level::ERROR, "uncaught non-standard exception in Node::tick");
            (void)fault();
            return false;
        }

        const std::int64_t raw_ns = (osal::MonotonicTimePoint::now() - start_tp).nanoseconds();
        const std::int64_t elapsed_ns = raw_ns > 0LL ? raw_ns : 0LL;

        tick_count_.fetch_add(1ULL, std::memory_order_relaxed);
        last_tick_ns_.store(elapsed_ns, std::memory_order_relaxed);

        std::int64_t observed_max = max_tick_ns_.load(std::memory_order_relaxed);
        while (elapsed_ns > observed_max
               && !max_tick_ns_.compare_exchange_weak(
                   observed_max,
                   elapsed_ns,
                   std::memory_order_relaxed,
                   std::memory_order_relaxed
               ))
        {}

        return true;
    }

    inline NodeStats Node::getStats() const noexcept
    {
        return NodeStats {
            tick_count_.load(std::memory_order_relaxed),
            last_tick_ns_.load(std::memory_order_relaxed),
            max_tick_ns_.load(std::memory_order_relaxed),
        };
    }

    inline void Node::resetStats() noexcept
    {
        tick_count_.store(0ULL, std::memory_order_relaxed);
        last_tick_ns_.store(0LL, std::memory_order_relaxed);
        max_tick_ns_.store(0LL, std::memory_order_relaxed);
    }

    inline std::string Node::resolveName(std::string_view path) const
    {
        if (path.empty())
        {
            throw std::invalid_argument("Node::resolveName: path must not be empty");
        }
        if (path.front() == '/')
        {
            return std::string(
                comm::layout::validateTopicPath(path.substr(1U), "Node::resolveName: path")
            );
        }

        (void)comm::layout::validateTopicPath(path, "Node::resolveName: path");
        const std::string_view base = getName();
        std::string resolved;
        resolved.reserve(base.size() + 1U + path.size());
        resolved.append(base);
        resolved.push_back('/');
        resolved.append(path);
        return resolved;
    }

    inline bool Node::hasConfig() const noexcept
    {
        return config_.has_value();
    }

    inline const utils::YAMLConfig& Node::getConfig() const
    {
        if (!config_.has_value())
        {
            throw std::logic_error("Node::getConfig: no YAMLConfig attached to node");
        }
        return *config_;
    }

    inline const utils::YAMLConfig* Node::tryGetConfig() const noexcept
    {
        return config_.has_value() ? &(*config_) : nullptr;
    }

    inline utils::Logger* Node::getLogger() const noexcept
    {
        return logger_.load(std::memory_order_acquire);
    }

    inline void Node::setLogger(utils::Logger* logger) noexcept
    {
        logger_.store(logger, std::memory_order_release);
    }

    inline bool Node::hasLifecycleService() const noexcept
    {
        return lifecycle_service_ != nullptr;
    }

    inline int Node::getLifecycleServiceWaitFD() const noexcept
    {
        return lifecycle_service_ != nullptr ? lifecycle_service_->getWaitFD() : -1;
    }

    inline std::string_view Node::getLifecycleServiceName() const noexcept
    {
        return lifecycle_service_ != nullptr ? lifecycle_service_->getServiceName()
                                             : std::string_view {};
    }

    inline std::size_t Node::processLifecycleService(std::size_t max_batch) noexcept
    {
        if (lifecycle_service_ == nullptr)
        {
            return 0U;
        }
        return lifecycle_service_->process(max_batch);
    }

    inline bool Node::onInit()
    {
        return user_callbacks_.on_init ? user_callbacks_.on_init() : true;
    }

    inline bool Node::onStart()
    {
        return user_callbacks_.on_start ? user_callbacks_.on_start() : true;
    }

    inline void Node::tick(const osal::TickInfo& info)
    {
        if (user_tick_)
        {
            user_tick_(info);
        }
    }

    inline void Node::onStop()
    {
        if (user_callbacks_.on_stop)
        {
            user_callbacks_.on_stop();
        }
    }

    inline void Node::onShutdown()
    {
        if (user_callbacks_.on_shutdown)
        {
            user_callbacks_.on_shutdown();
        }
    }

    inline void Node::enterSafeState() {}

    inline void Node::onError(LifecycleState prev_state)
    {
        if (user_callbacks_.on_error)
        {
            user_callbacks_.on_error(prev_state);
        }
    }

    inline bool Node::onRecover()
    {
        return user_callbacks_.on_recover ? user_callbacks_.on_recover() : false;
    }

    inline void Node::onTransition(const TransitionResult& result)
    {
        if (user_callbacks_.on_transition)
        {
            user_callbacks_.on_transition(result);
        }
    }

    inline bool Node::onAfterInit()
    {
        return true;
    }

    inline void Node::onBeforeStop() {}

    inline void Node::onBeforeError(LifecycleState) {}

    inline void Node::onBeforeShutdown() {}

    inline void Node::onAfterTransition(const TransitionResult&) {}

    inline void Node::log(
        utils::LogLevel::level lvl,
        std::string_view msg,
        const std::source_location& loc
    ) const noexcept
    {
        utils::Logger* target = logger_.load(std::memory_order_acquire);
        if (target != nullptr)
        {
            (void)target->log(lvl, getName(), msg, loc);
        }
    }

} // namespace core
} // namespace mar

#endif //! IMPL__CORE__NODE_IMPL_HPP
