#pragma once
#include <action_msgs/srv/cancel_goal.hpp>
#include <gtest/gtest.h>
#include <rclcpp/executors.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp_action/client.hpp>
#include <rclcpp_action/create_client.hpp>

namespace mrover {
    // so that we can use nice time literals like 50ms
    using namespace std::chrono_literals;

    template<class node_t>
    class NodeHarness : public ::testing::Test {
    protected:
        std::shared_ptr<node_t> node;

        void SetUp() override {
            node = std::make_shared<node_t>();
        }

        static void SetUpTestSuite() {
            rclcpp::init(0, nullptr);
        }

        static void TearDownTestSuite() {
            rclcpp::shutdown();
        }
    };

    struct SimClock {
        explicit SimClock(const std::shared_ptr<rclcpp::Clock>& clock) : clock(clock), running(true) {
            {
                std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
                // set time before enabling so that we don't jump back to the epoch
                EXPECT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), std::chrono::system_clock::now().time_since_epoch().count()), RCL_RET_OK);
                EXPECT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
            }

            auto [real_time, sim_time] = getTime();
            std::cout << "sim clock started. real time: " << real_time << ", sim time: " << sim_time << std::endl;

            std::thread thread(&SimClock::ticker, this);
            thread.detach();
        }

        ~SimClock() {
            running.store(false);
        }

        void setTimeScale(double scale) {
            std::lock_guard<std::mutex> lock(m);
            auto [real_time, sim_time] = getTime();
            time_offset = std::chrono::duration_cast<std::chrono::nanoseconds>(sim_time - scale * real_time);
            time_scale = scale;
        }

        auto getTimeScale() -> double {
            std::lock_guard<std::mutex> lock(m);
            return time_scale;
        }

        template<typename TimeRep, typename TimePeriod>
        void skipTime(std::chrono::duration<TimeRep, TimePeriod> duration) {
            std::lock_guard<std::mutex> lock(m);
            time_offset += duration;
        }

    private:
        std::mutex m;
        std::chrono::nanoseconds time_offset{0};
        double time_scale{1};
        std::shared_ptr<rclcpp::Clock> clock;
        std::atomic<bool> running;

        auto getTime() -> std::pair<std::chrono::duration<int64_t, std::nano>, std::chrono::duration<int64_t, std::nano>> {
            auto real_time = std::chrono::system_clock::now().time_since_epoch();
            auto sim_time = std::chrono::duration_cast<std::chrono::nanoseconds>(time_scale * real_time + time_offset);
            return {real_time, sim_time};
        }

        void ticker() {
            auto next = std::chrono::steady_clock::now();
            auto period = 1ms;

            while (running.load()) {
                std::chrono::duration<int64_t, std::nano> sim_time{};

                {
                    std::lock_guard<std::mutex> lock(m);
                    sim_time = getTime().second;
                }

                {
                    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
                    (void)rcl_set_ros_time_override(clock->get_clock_handle(), sim_time.count());
                }

                next += period;
                std::this_thread::sleep_until(next);
            }
            std::cout << "clock thread done" << std::endl;
        }
    };

    template<class harness_t>
    class NodeRosHarness : public harness_t {
    protected:
        using harness_t::node;
        std::shared_ptr<rclcpp::Node> harness_node;
        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
        std::unique_ptr<SimClock> clock;

        void SetUp() override {
            harness_t::SetUp();
            harness_node = std::make_shared<rclcpp::Node>("harness_node");
            executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

            clock = std::make_unique<SimClock>(node->get_clock());
            ASSERT_FALSE(::testing::Test::HasFailure());

            executor->add_node(harness_node);
            executor->add_node(node);
        }

        void TearDown() override {
            // need to destroy the clock before the node dies
            clock.reset();
        }

        template<typename MsgT>
        void publish(const MsgT& msg, const std::string& topic) {
            auto pub = getOrCreate(publisher_map, topic, [&]() -> auto {
                return harness_node->create_publisher<MsgT>(topic, 10);
            });
            pub->publish(msg);
        }

        template<typename MsgT, typename TimeRep, typename TimePeriod>
        auto subOne(const std::string& topic, std::chrono::duration<TimeRep, TimePeriod> timeout) -> std::optional<MsgT> {
            auto sub = getOrCreate(subscription_map, topic, [&]() -> auto {
                auto ptr = std::make_shared<SubWrapper<MsgT>>();
                // need to use a weak pointer to prevent ownership loop that causes memory leak
                std::weak_ptr<SubWrapper<MsgT>> weak_ptr = ptr;
                ptr->sub = harness_node->create_subscription<MsgT>(topic, 1, [weak_ptr](MsgT::ConstSharedPtr const& msg) -> void {
                    if (auto locked = weak_ptr.lock())
                        locked->msg = *msg;
                });
                return ptr;
            });

            sub->msg.reset();
            auto start_time = std::chrono::steady_clock::now();

            // spin until we get a message or time out
            while (rclcpp::ok()) {
                if (start_time + timeout / clock->getTimeScale() < std::chrono::steady_clock::now())
                    break;

                executor->spin_once();

                if (sub->msg.has_value())
                    return sub->msg;
            }

            return std::nullopt;
        }

        // TODO: think about making this return a shared pointer that can be null rather than wrapping in an optional
        template<typename SrvT, typename TimeRep = int64_t, typename TimePeriod = std::milli>
        auto sendRequest(std::shared_ptr<typename SrvT::Request> req, const std::string& name, std::chrono::duration<TimeRep, TimePeriod> timeout = 50ms) -> std::optional<typename SrvT::Response> {
            auto cli = getOrCreate(client_map, name, [&]() -> auto {
                return harness_node->create_client<SrvT>(name);
            });
            if (!cli->wait_for_service(1s)) return std::nullopt;

            auto response_future = cli->async_send_request(req);
            auto status = executor->spin_until_future_complete(response_future, timeout / clock->getTimeScale());
            if (status != rclcpp::FutureReturnCode::SUCCESS) return std::nullopt;
            return *response_future.get();
        }

        template<typename ActionT, typename TimeRep = int64_t, typename TimePeriod = std::milli>
        auto sendGoalSync(ActionT::Goal goal, const std::string& name, std::chrono::duration<TimeRep, TimePeriod> timeout = 50ms) -> std::shared_ptr<rclcpp_action::ClientGoalHandle<ActionT>> {
            auto fn = [&](auto cli) -> auto { return cli->async_send_goal(goal); };
            return actionFunc<ActionT, std::shared_ptr<rclcpp_action::ClientGoalHandle<ActionT>>>(name, timeout, fn);
        }

        template<typename ActionT, typename TimeRep, typename TimePeriod>
        auto getResult(std::shared_ptr<rclcpp_action::ClientGoalHandle<ActionT>> goal, const std::string& name, std::chrono::duration<TimeRep, TimePeriod> timeout) -> std::optional<typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult> {
            auto fn = [&](auto cli) -> auto { return cli->async_get_result(goal); };
            return actionFunc<ActionT, std::optional<typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult>>(name, timeout, fn);
        }

        template<typename ActionT, typename TimeRep, typename TimePeriod>
        auto cancelGoal(std::shared_ptr<rclcpp_action::ClientGoalHandle<ActionT>> goal, const std::string& name, std::chrono::duration<TimeRep, TimePeriod> timeout) -> std::shared_ptr<action_msgs::srv::CancelGoal_Response> {
            auto fn = [&](auto cli) -> auto { return cli->async_cancel_goal(goal); };
            return actionFunc<ActionT, std::shared_ptr<action_msgs::srv::CancelGoal_Response>>(name, timeout, fn);
        }

    private:
        std::unordered_map<std::string, std::shared_ptr<rclcpp::PublisherBase>> publisher_map;
        std::unordered_map<std::string, std::shared_ptr<rclcpp::ClientBase>> client_map;
        std::unordered_map<std::string, std::shared_ptr<rclcpp_action::ClientBase>> action_client_map;

        struct SubBase {
            virtual ~SubBase() = default;
        };

        template<typename MsgT>
        struct SubWrapper : SubBase {
            std::shared_ptr<rclcpp::Subscription<MsgT>> sub;
            std::optional<MsgT> msg;
        };

        std::unordered_map<std::string, std::shared_ptr<SubBase>> subscription_map;

        template<typename BaseT, typename FactoryFn>
        auto getOrCreate(std::unordered_map<std::string, std::shared_ptr<BaseT>>& map, const std::string& name, FactoryFn fun) {
            using DerivedT = std::invoke_result_t<FactoryFn>::element_type;
            auto it = map.find(name);
            if (it != map.end()) {
                auto result = std::dynamic_pointer_cast<DerivedT>(it->second);
                return result;
            }

            auto created = fun();
            map.emplace(name, created);
            return created;
        }

        template<typename ActionT, typename ReturnT, typename TimeRep, typename TimePeriod, typename F>
        auto actionFunc(const std::string& name, std::chrono::duration<TimeRep, TimePeriod> timeout, F func) -> ReturnT {
            auto cli = getOrCreate(action_client_map, name, [&]() -> auto {
                return rclcpp_action::create_client<ActionT>(harness_node, name);
            });
            if (!cli->wait_for_action_server(1s)) return {};

            auto future = func(cli);
            auto status = executor->spin_until_future_complete(future, timeout / clock->getTimeScale());

            if (status != rclcpp::FutureReturnCode::SUCCESS) return {};
            return future.get();
        }
    };
}
