// Copyright 2023, IRVS Laboratory, Kyushu University, Japan.

//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at

//      http://www.apache.org/licenses/LICENSE-2.0

// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "tms_ts_primitive/leaf_node_base.hpp"

using std::placeholders::_1;
using namespace BT;
using namespace std::chrono_literals;

LeafNodeBase::LeafNodeBase(const std::string& name, const NodeConfiguration& config) : CoroActionNode(name, config)
{
  node_ = rclcpp::Node::make_shared(name);
  callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
  Optional<std::string> model_name = getInput<std::string>("model_name");
  // Optional<std::string> record_name = getInput<std::string>("record_name");
  Optional<std::string> primitive_name = getInput<std::string>("primitive_name");
  // Optional<std::string> read_direction = getInput<std::string>("read_direction");
   goal_.model_name = model_name.value();

  // if (read_direction) {
  //   goal_.read_direction = read_direction.value();
  // }

    // if (!model_name || !record_name || !primitive_name) {
    //   RCLCPP_ERROR(node_->get_logger(),
    //     "[LeafNode] missing port or placeholder not expanded"
    //   );
    //   throw RuntimeError("missing port");
    // }

  // goal_.record_name = record_name.value();
  primitive_name_ = model_name.value() + "/" + primitive_name.value();
  RCLCPP_INFO(node_->get_logger(), "model_name: %s", goal_.model_name.c_str());
  // RCLCPP_INFO(node_->get_logger(), "record_name: %s", goal_.record_name.c_str());
  result_ = rclcpp_action::ClientGoalHandle<tms_msg_ts::action::LeafNodeBase>::WrappedResult();
  model_name_ = model_name.value();
  LeafNodeBase::createSkipSubscription();
  LeafNodeBase::createActionClient(primitive_name_);
}

// ユーザーからのprimitiveスキップ要求を受け取るsubscriptionを作成する関数
// callback_group_ に登録するため、tick()内の callback_group_executor_ の spin で処理される
void LeafNodeBase::createSkipSubscription()
{
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = callback_group_;

  skip_sub_ = node_->create_subscription<std_msgs::msg::String>(
      SKIP_TOPIC_NAME, rclcpp::QoS(1).reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        // "model_name" または "model_name/primitive_name" が一致した場合のみ受け付ける
        if (msg->data == model_name_ || msg->data == primitive_name_)
        {
          if (status() == NodeStatus::RUNNING)
          {
            RCLCPP_WARN(node_->get_logger(), "[SKIP] Skip request received for %s", primitive_name_.c_str());
            skip_requested_ = true;
          }
        }
      },
      sub_options);
}

// 実行中のprimitiveをcancelし、BTにはSUCCESSを返す関数
// halt()と異なり、primitiveがcancelに応答しない場合でも skip_cancel_timeout_ で打ち切ってSUCCESSを返す
NodeStatus LeafNodeBase::skip_and_succeed()
{
  skip_requested_ = false;
  RCLCPP_WARN(node_->get_logger(), "[SKIP] Cancelling %s and returning SUCCESS to the BT.", primitive_name_.c_str());

  if (goal_handle_)
  {
    callback_group_executor_.spin_some();
    auto goal_status = goal_handle_->get_status();

    if (goal_status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
        goal_status == action_msgs::msg::GoalStatus::STATUS_EXECUTING)
    {
      auto future_cancel = action_client_->async_cancel_goal(goal_handle_);
      // use_sim_time の影響を受けないよう steady_clock でタイムアウトを測る
      const auto deadline = std::chrono::steady_clock::now() + skip_cancel_timeout_;
      bool cancel_accepted = false;
      bool finished = false;

      while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
      {
        if (!cancel_accepted)
        {
          auto cancel_result = callback_group_executor_.spin_until_future_complete(future_cancel, std::chrono::milliseconds(100));
          if (cancel_result != rclcpp::FutureReturnCode::SUCCESS)
          {
            continue;
          }
          cancel_accepted = true;
          RCLCPP_INFO(node_->get_logger(), "[SKIP] Cancel request for %s was received by the primitive.", primitive_name_.c_str());
        }
        else
        {
          callback_group_executor_.spin_once(std::chrono::milliseconds(100));
        }

        goal_status = goal_handle_->get_status();
        if (goal_status == action_msgs::msg::GoalStatus::STATUS_CANCELED ||
            goal_status == action_msgs::msg::GoalStatus::STATUS_ABORTED ||
            goal_status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED)
        {
          finished = true;
          break;
        }
      }

      if (finished)
      {
        RCLCPP_INFO(node_->get_logger(), "[SKIP] %s stopped (goal status: %d).", primitive_name_.c_str(), goal_status);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "[SKIP] %s did not confirm cancellation within %ld ms. Proceeding to the next BT node anyway.",
                     primitive_name_.c_str(), static_cast<long>(skip_cancel_timeout_.count()));
      }
    }
  }

  goal_handle_.reset();
  goal_result_available_ = false;
  return NodeStatus::SUCCESS;
}

// action clientを新たに作�?�する関数
void LeafNodeBase::createActionClient(const std::string& primitive_name)
{
  auto options_client = rcl_action_client_get_default_options();
  options_client.goal_service_qos = rclcpp::QoS(10).reliable().durability_volatile().get_rmw_qos_profile();
  options_client.result_service_qos = rclcpp::QoS(10).reliable().durability_volatile().get_rmw_qos_profile();
  options_client.cancel_service_qos = rclcpp::QoS(10).reliable().durability_volatile().get_rmw_qos_profile();
  options_client.feedback_topic_qos = rclcpp::QoS(10).reliable().durability_volatile().get_rmw_qos_profile();
  options_client.status_topic_qos = rclcpp::QoS(10).reliable().durability_volatile().get_rmw_qos_profile();

  action_client_ = rclcpp_action::create_client<tms_msg_ts::action::LeafNodeBase>(node_, primitive_name, callback_group_, options_client);

  RCLCPP_DEBUG(node_->get_logger(), "Waiting for \"%s\" action server", primitive_name.c_str());
  if (!action_client_->wait_for_action_server(5s))
  {
    RCLCPP_ERROR(node_->get_logger(), "\"%s\" action server not available after waiting for 5 s", primitive_name.c_str());
    throw std::runtime_error(std::string("Action server ") + primitive_name + std::string(" not available"));
  }
}

// action clientのgoal,feedback,resultに対応するcallback関数をこの関数�?で定義
void LeafNodeBase::send_new_goal()
{
  goal_result_available_ = false;
  auto send_goal_options = typename rclcpp_action::Client<tms_msg_ts::action::LeafNodeBase>::SendGoalOptions();

  send_goal_options.result_callback =
      [this](const typename rclcpp_action::ClientGoalHandle<tms_msg_ts::action::LeafNodeBase>::WrappedResult& result) {
        // スキップ後にcancel結果が遅れて届いた場合、goal_handle_ がnullになっているので確認する
        if (this->goal_handle_ && this->goal_handle_->get_goal_id() == result.goal_id)
        {
          goal_result_available_ = true;
          result_ = result;
        }
      };

  send_goal_options.feedback_callback =
      [this](typename rclcpp_action::ClientGoalHandle<tms_msg_ts::action::LeafNodeBase>::SharedPtr,
             const std::shared_ptr<const typename tms_msg_ts::action::LeafNodeBase::Feedback> feedback) {
        feedback_ = feedback;
      };

  future_goal_handle_ = std::make_shared<
      std::shared_future<typename rclcpp_action::ClientGoalHandle<tms_msg_ts::action::LeafNodeBase>::SharedPtr>>(
      action_client_->async_send_goal(goal_, send_goal_options));

  time_goal_sent_ = node_->now();
}



bool LeafNodeBase::is_future_goal_handle_complete(std::chrono::milliseconds& elapsed)
{
  auto remaining = server_timeout_ - elapsed;
  if (remaining <= std::chrono::milliseconds(0)) // 1: Faied to send goal becaseuse of timeout defined by user on Action Client.
  {
    future_goal_handle_.reset();
    return false;
  }
  auto timeout = remaining > bt_loop_duration_ ? bt_loop_duration_ : remaining;
  auto result = callback_group_executor_.spin_until_future_complete(*future_goal_handle_, timeout);
  elapsed += timeout;
  if (result == rclcpp::FutureReturnCode::INTERRUPTED) // 2: Goal request was interrupted by errors caused on Action Client. (e.g., node shutdown or external interruption).
  {
    this -> halt_bef();
    future_goal_handle_.reset(); 
    throw std::runtime_error("send_goal failed");
  }
  if (result == rclcpp::FutureReturnCode::SUCCESS) // 3: Succeeded to send goal. Action Server received the goal and returned the goal response.
  {
    goal_handle_ = future_goal_handle_->get();
    future_goal_handle_.reset();
    if (!goal_handle_)
    {
      throw std::runtime_error("Goal was rejected by the action server");
    }
    return true;
  }
  // 4: Timed out while waiting for the Action Server to respond to the goal request. (rclcpp::FutureReturnCode::TIMEOUT)
  return false;
}

void LeafNodeBase::halt_bef() 
{
    RCLCPP_WARN(node_->get_logger(), "Attempting to cancel all goals..."); 

    bool cancel_response_received = false;
    // free 関数版の spin_until_future_complete はこの callback_group_ を登録せず cancel 応答が
    // 永久 TIMEOUT になるため、halt() と同じく callback_group_executor_ で待つ。試行回数も有限にする。
    const int max_cancel_attempts = 5;
    int attempt = 0;

    while (rclcpp::ok() && attempt < max_cancel_attempts) {
        ++attempt;
        auto future_cancel = action_client_->async_cancel_all_goals();
        auto cancel_result = callback_group_executor_.spin_until_future_complete(future_cancel, std::chrono::seconds(1));

        if (cancel_result == rclcpp::FutureReturnCode::SUCCESS) {
            // 応答到達は機体停止の保証にならない (goal 未 accept なら後から動き出す余地が残る)。
            auto resp = future_cancel.get();
            const int return_code = resp ? static_cast<int>(resp->return_code) : -1;
            const std::size_t num_canceling = resp ? resp->goals_canceling.size() : 0;
            if (resp && resp->return_code == action_msgs::srv::CancelGoal::Response::ERROR_NONE && num_canceling > 0) {
                RCLCPP_INFO(node_->get_logger(),
                            "Cancel request acknowledged by server on attempt %d: return_code=%d, %zu goal(s) canceling. "
                            "The machine may still be moving: engage the hydraulic lock (physical remote control) "
                            "and visually confirm the machine has stopped.",
                            attempt, return_code, num_canceling);
            } else {
                RCLCPP_WARN(node_->get_logger(),
                            "Cancel response received on attempt %d but no goal was cancelled on the server "
                            "(return_code=%d, %zu goal(s) canceling; an in-flight goal may still be accepted later). "
                            "Engage the hydraulic lock (physical remote control) and visually confirm the machine has stopped.",
                            attempt, return_code, num_canceling);
            }
            cancel_response_received = true;
            break;
        } else if (cancel_result == rclcpp::FutureReturnCode::TIMEOUT) {
            RCLCPP_WARN(node_->get_logger(), "Timeout while cancelling all goals (attempt %d/%d). Retrying... ", attempt, max_cancel_attempts);
        } else if (cancel_result == rclcpp::FutureReturnCode::INTERRUPTED) {
            RCLCPP_WARN(node_->get_logger(), "Cancellation interrupted (attempt %d/%d). Retrying... ", attempt, max_cancel_attempts);
        } else {
            RCLCPP_WARN(node_->get_logger(), "Failed to cancel all goals (attempt %d/%d). Retrying... ", attempt, max_cancel_attempts);
        }
    }
    if (!cancel_response_received) {
        RCLCPP_ERROR(node_->get_logger(),
                     "[EMERGENCY] No cancel response after %d attempt(s) (or rclcpp is shutting down). Giving up on cancel. "
                     "Engage the hydraulic lock (physical remote control) and visually confirm the machine has stopped, then Ctrl+C. "
                     "(キャンセル応答なし: リモコンで油圧ロックをかけ、機体の停止を目視で確認してから Ctrl+C で終了してください)",
                     attempt);
    }
    setStatus(BT::NodeStatus::IDLE);
}


void LeafNodeBase::halt()
{
    if (should_cancel_goal())
    {
        RCLCPP_INFO(node_->get_logger(), "Attempting to cancel goal for %s", primitive_name_.c_str());
        auto future_cancel = action_client_->async_cancel_goal(goal_handle_);
        const int max_attempts = cancel_process_count_ > 0 ? cancel_process_count_ : 1;
        bool terminal_status_seen = false;

        for (int attempt = 1; rclcpp::ok() && attempt <= max_attempts; ++attempt)
        {
            const auto cancel_result = callback_group_executor_.spin_until_future_complete(
                future_cancel, std::chrono::milliseconds(1000));

            if (cancel_result == rclcpp::FutureReturnCode::SUCCESS)
            {
                callback_group_executor_.spin_some();
                const auto status = goal_handle_->get_status();
                if (status == action_msgs::msg::GoalStatus::STATUS_CANCELED)
                {
                    RCLCPP_INFO(node_->get_logger(), "Server confirmed goal cancellation for %s", primitive_name_.c_str());
                    terminal_status_seen = true;
                    break;
                }
                if (status == action_msgs::msg::GoalStatus::STATUS_ABORTED)
                {
                    RCLCPP_WARN(node_->get_logger(), "Server aborted the goal for %s", primitive_name_.c_str());
                    terminal_status_seen = true;
                    break;
                }
                if (status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED)
                {
                    RCLCPP_WARN(node_->get_logger(), "Server finished the goal for %s as SUCCEEDED before the cancel took effect.", primitive_name_.c_str());
                    terminal_status_seen = true;
                    break;
                }
                RCLCPP_WARN(node_->get_logger(),
                            "Cancel response received for %s, but goal status is still %d "
                            "(attempt %d/%d). This does not prove that the machine stopped.",
                            primitive_name_.c_str(), status, attempt, max_attempts);
            }
            else if (cancel_result == rclcpp::FutureReturnCode::INTERRUPTED)
            {
                RCLCPP_WARN(node_->get_logger(), "Cancellation interrupted for %s (attempt %d/%d).",
                            primitive_name_.c_str(), attempt, max_attempts);
                future_cancel = action_client_->async_cancel_goal(goal_handle_);
            }
            else
            {
                RCLCPP_WARN(node_->get_logger(),
                            "Waiting for goal cancellation response for %s (attempt %d/%d).",
                            primitive_name_.c_str(), attempt, max_attempts);
            }
            callback_group_executor_.spin_some();
            std::this_thread::sleep_for(bt_loop_duration_);
        }
        if (!terminal_status_seen)
        {
            RCLCPP_ERROR(node_->get_logger(),
                         "[EMERGENCY] No terminal goal status for %s after %d bounded attempt(s). "
                         "A cancel response is not proof that the machine stopped. Engage the hydraulic lock "
                         "(physical remote control), visually confirm the machine has stopped, then Ctrl+C.",
                         primitive_name_.c_str(), max_attempts);
        }
    }
    setStatus(BT::NodeStatus::IDLE);
}


// 今後、pkillしていた部分に第2系統のキャンセル処理を追加する予定のため、halt_bef関数は消さないこと
// void LeafNodeBase::halt_bef() // Since goal_handle_ is invalid, all goals on the Action Client are canceled using async_cancel_all_goals().
// {
//     auto future_cancel = action_client_->async_cancel_all_goals();
//     auto cancel_result = rclcpp::spin_until_future_complete(node_->get_node_base_interface(), future_cancel, std::chrono::seconds(1));
//     const char* script_command = "pkill -9 -f ros";

//     if (cancel_result == rclcpp::FutureReturnCode::SUCCESS) {
//       RCLCPP_INFO(node_->get_logger(), "All goals have been successfully cancelled.");
//     } else if (cancel_result == rclcpp::FutureReturnCode::TIMEOUT) {
//       RCLCPP_ERROR(node_->get_logger(), "Timeout occurred while cancelling all goals. For the safety, executing script to kill ROS processes...");
//       system(script_command);
//     } else if (cancel_result == rclcpp::FutureReturnCode::INTERRUPTED) {
//       RCLCPP_ERROR(node_->get_logger(), "Cancellation was interrupted. For the safety, executing script to kill ROS processes...");
//       system(script_command);
//     } else {
//       RCLCPP_ERROR(node_->get_logger(), "Failed to cancel all goals. For the safety, executing script to kill ROS processes...");
//       system(script_command);
//     }
//     setStatus(BT::NodeStatus::IDLE);
// }


// 今後、pkillしていた部分に第2系統のキャンセル処理を追加する予定のため、halt関数は消さないこと
// void LeafNodeBase::halt()
// {
//     if (should_cancel_goal())
//     {
//         RCLCPP_INFO(node_->get_logger(), "Attempting to cancel goal for %s", primitive_name_.c_str());
//         auto future_cancel = action_client_->async_cancel_goal(goal_handle_);
//         auto cancel_result = rclcpp::FutureReturnCode::TIMEOUT;
//         const char* script_command = "pkill -9 -f ros";

//         while (true) 
//         {
//             cancel_result = callback_group_executor_.spin_until_future_complete(future_cancel, std::chrono::milliseconds(100));

//             if (cancel_result == rclcpp::FutureReturnCode::SUCCESS)
//             {
//                 RCLCPP_INFO(node_->get_logger(), "Action server implemented on %s is received the cancel request.", primitive_name_.c_str());
                
//                 callback_group_executor_.spin_some(); 
//                 auto status = goal_handle_->get_status();

//                 // STATUS: 0 = STATUS_UNKNOWN, 1 = STATUS_ACCEPTED, 2 = STATUS_EXECUTING, 3 = STATUS_CANCELING, 
//                 //         4 = STATUS_SUCCEEDED, 5 = STATUS_ABORTED, 6 = STATUS_CANCELED, 7 = STATUS_LOST

//                 if (status == 6)
//                 {
//                     RCLCPP_INFO(node_->get_logger(), "Server confirmed goal cancellation for %s", primitive_name_.c_str());
//                     break; 
//                 }
//                 else if (status == 3)
//                 {
//                     RCLCPP_WARN(node_->get_logger(), "Server is processing the goal cancellation for %s...", primitive_name_.c_str());
//                 }
//                 else
//                 {
//                     RCLCPP_WARN(node_->get_logger(), "The status of %s is lost. Serching...", primitive_name_.c_str());
//                     // RCLCPP_INFO(node_->get_logger(), "Node status: %d", status);
//                     cancel_process_count_= cancel_process_count_ - 1;
//                 }
//             }
//             else if (cancel_result == rclcpp::FutureReturnCode::INTERRUPTED)
//             {
//                 RCLCPP_WARN(node_->get_logger(), "Cancellation interrupted for %s. After %d trial, all nodes will be forcibly shutdown. ", primitive_name_.c_str(),cancel_process_count_);
//                 future_cancel = action_client_->async_cancel_goal(goal_handle_); 
//                 cancel_process_count_= cancel_process_count_ - 1;
//             }
//             else
//             {
//                 RCLCPP_WARN(node_->get_logger(), "Waiting for goal cancellation to complete for %s...", primitive_name_.c_str());
//                 cancel_process_count_= cancel_process_count_ - 1;
//             }

//             if (cancel_process_count_ == 0)
//             {
//                 RCLCPP_ERROR(node_->get_logger(), "For the safety, executing script to kill ROS processes... ");
//                 system(script_command);
//             }
//         }
//     }
//     setStatus(BT::NodeStatus::IDLE);
// }



bool LeafNodeBase::should_cancel_goal()
{
  if (status() != BT::NodeStatus::RUNNING)
  {
    return false;
  }
  if (!goal_handle_)
  {
    return false;
  }

  callback_group_executor_.spin_some();
  auto status = goal_handle_->get_status();

  return status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
         status == action_msgs::msg::GoalStatus::STATUS_EXECUTING;
}


NodeStatus LeafNodeBase::tick()
{
  if (status() == NodeStatus::IDLE)
  {
    setStatus(NodeStatus::RUNNING);
    should_send_goal_ = true;

    Optional<std::string> read_direction = getInput<std::string>("read_direction");

    if (read_direction) {
      goal_.read_direction = read_direction.value();
    }

    // ============================================================
    // blade_hold
    // ============================================================
    Optional<bool> blade_hold = getInput<bool>("blade_hold");

    if (blade_hold) {goal_.blade_hold = blade_hold.value();

      RCLCPP_INFO(
        node_->get_logger(),
        "[LeafNode] blade_hold=%s",
        goal_.blade_hold ? "true" : "false");
    }
    else {
      // blade_hold が指定されていない場合は false
      goal_.blade_hold = false;

      RCLCPP_INFO(
        node_->get_logger(),
        "[LeafNode] blade_hold is not provided. Using false.");
    }

    Optional<std::string> record_name = getInput<std::string>("record_name");
    if (!record_name) {
      RCLCPP_ERROR(node_->get_logger(),
        "record_name port not provided: %s", record_name.error().c_str());
      return NodeStatus::FAILURE;
    }
    goal_.record_name = record_name.value();

    if (!should_send_goal_)
    {
      return NodeStatus::FAILURE;
    }

    // このノードが実行されていない間に届いたスキップ要求は無効にする
    callback_group_executor_.spin_some();
    skip_requested_ = false;

    LeafNodeBase::send_new_goal();
  }

  try
  {
    if (future_goal_handle_)
    {
      auto elapsed = (node_->now() - time_goal_sent_).to_chrono<std::chrono::milliseconds>();
      if (!is_future_goal_handle_complete(elapsed))
      {
        if (elapsed < server_timeout_)
        {
          return BT::NodeStatus::RUNNING;
        }
        RCLCPP_WARN(node_->get_logger(), "Timed out while waiting for primitive to acknowledge goal request for %s",primitive_name_.c_str());
        this->halt_bef();
        future_goal_handle_.reset();   

        return BT::NodeStatus::FAILURE;
      }
    }

    if (rclcpp::ok() && !goal_result_available_)
    {
      feedback_.reset();
      auto goal_status = goal_handle_->get_status();
      if (goal_updated_ && (goal_status == action_msgs::msg::GoalStatus::STATUS_EXECUTING || 
                            goal_status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED))
      {
        goal_updated_ = false;
        send_new_goal();
        auto elapsed = (node_->now() - time_goal_sent_).to_chrono<std::chrono::milliseconds>();
        if (!is_future_goal_handle_complete(elapsed))
        {
          if (elapsed < server_timeout_)
          {
            return BT::NodeStatus::RUNNING;
          }
          RCLCPP_WARN(node_->get_logger(),
                      "Timed out while waiting for action server to acknowledge goal request for %s subatsk",
                      primitive_name_.c_str());
          future_goal_handle_.reset(); 
          this->halt(); 

          if (!should_cancel_goal())
          {
              RCLCPP_INFO(node_->get_logger(), "Server confirmed cancellation or goal was already stopped.");
          }
          else
          {
              RCLCPP_WARN(node_->get_logger(), "Server failed to confirm cancellation.");
          }
          return BT::NodeStatus::FAILURE;
        }
      }

      callback_group_executor_.spin_some();

      // ユーザーからスキップ要求があれば、primitiveをcancelしてSUCCESSを返す
      if (skip_requested_ && !goal_result_available_)
      {
        return skip_and_succeed();
      }

      if (!goal_result_available_)
      {
        return BT::NodeStatus::RUNNING;
      }
    }
  }
  catch (const std::runtime_error& e)
  {
    if (e.what() == std::string("send_goal failed") || e.what() == std::string("Goal was rejected by the action server"))
    {
      return BT::NodeStatus::FAILURE;
    }
    else
    {
      throw e;
    }
  }

  switch (result_.code)
  {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(node_->get_logger(), "Succeeded the Primitive");
      bt_status = NodeStatus::SUCCESS;
      break;

    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_INFO(node_->get_logger(), "Aborted the Primitive");
      bt_status = NodeStatus::FAILURE;
      break;

    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO(node_->get_logger(), "Canceled the Primitive");
      bt_status = NodeStatus::FAILURE;
      break;

    default:
      throw std::logic_error("BtActionNode::Tick: invalid status value");
  }

  goal_handle_.reset();
  return bt_status;
};
