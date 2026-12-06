**ROS 2** (Robot Operating System 2) is a middleware framework for building modular robotics software. Unlike a traditional operating system, it runs on top of a host OS such as Linux, RTOS, or Windows and provides discovery, transport, serialization, lifecycle management, and tooling across distributed processes.

## Core Graph Entities

ROS 2 organizes robot software into a computation graph of independent processes and communication channels:

- **Nodes:** Single-purpose worker processes or components (such as a camera driver, perception node, or trajectory planner) that execute callbacks and exchange data.
- **Topics:** Asynchronous, many-to-many publish/subscribe streams typed by message definitions (such as sensor frames, IMU readings, or odometry).
- **Services:** Synchronous request/response calls from a client to a server for short operations (such as toggling a mode or querying state).
- **Actions:** Long-running, goal-driven tasks built on top of topics and services that support goal acceptance, periodic feedback, cancellation, and a final result (such as navigating to a waypoint).
- **Parameters:** Typed configuration values attached to each node that support runtime reads, updates, and validation callbacks.

## Middleware and Abstraction Layers

ROS 2 decouples application logic from underlying transport and OS details through layered interfaces:

  

|**Layer**|**Role**|**Examples**|
|---|---|---|
|**Client Libraries**|Expose ROS 2 graph APIs in idiomatic target languages|`rclcpp` (C++), `rclpy` (Python)|
|**Client Library (`rcl`)**|Implements shared C logic for nodes, timers, parameters, and graph entities|Common C core beneath language wrappers|
|**Middleware Interface (`rmw`)**|Abstracts transport APIs so underlying middleware can be swapped without rewriting nodes|`rmw_fastrtps_cpp`, `rmw_cyclonedds_cpp`, `rmw_zenoh_cpp`|
|**Transport / Middleware**|Handles peer discovery, serialization, reliability, and network/shared-memory delivery|DDS or Zenoh|

## Execution, Lifecycle, and Coordinate Systems

Production ROS 2 systems rely on several built-in mechanisms to coordinate timing, startup state, and spatial transforms:

  

- **Executors and Callback Groups:** Manage thread scheduling, timer triggers, and subscription/service/action callbacks so fast control loops do not stall behind heavy inference or I/O callbacks.
    
- **Managed Lifecycle Nodes:** Add explicit state transitions (`unconfigured`, `inactive`, `active`, `finalized`) so system bring-up and fault recovery occur in a deterministic order.
    
- **TF2:** Tracks time-stamped coordinate frames across robot links, sensors, and world references so downstream nodes can transform poses and point clouds accurately.
    
- **Quality of Service (QoS):** Configures reliability (`best_effort` vs. `reliable`), durability (`volatile` vs. `transient_local`), history depth, and deadlines per endpoint to match lossy sensor streams or critical control commands.
    

## Build, Launch, and Tooling Ecosystem

ROS 2 pairs runtime libraries with standard packaging and diagnostic tools:

- **Workspaces and `ament` / `colcon`:** `ament` provides CMake and Python build/linting macros for packages, while `colcon` builds, tests, and installs multi-package workspaces.
- **Launch Systems:** Declarative Python, XML, or YAML launch files start groups of nodes, pass parameters and remappings, and set environment variables.
- **`ros2` CLI and `rosbag2`:** The command-line interface inspects active graphs, echoes topics, calls services, and records or replays time-series data via `rosbag2`.

## Node vs. Action in ROS 2

- **Node:** A modular software unit that owns execution (callbacks, timers, publishers, subscribers, action servers/clients) and has its own identity, name, namespace, and parameters in the ROS 2 graph. One node can host multiple topics, services, and actions at once.
    
- **Action:** A three-part asynchronous task protocol (**Goal**, **Feedback**, **Result**) used when a client node asks a server node to perform something that takes time and may need progress updates or cancellation (for example, `NavigateToPose` or `FollowJointTrajectory`).
    

|**Aspect**|**Node**|**Action**|
|---|---|---|
|**Category**|Graph participant / execution unit|Communication / task protocol|
|**Role**|Runs logic, holds state/parameters, exposes interfaces|Coordinates a multi-step job with progress & cancellation|
|**Lifespan**|Lives while the process/component is active|Exists per task execution (goal request to completion/cancel/abort)|
|**Analogy**|A department or worker (e.g., _Navigation Node_)|A work order with status updates and a final sign-off|

## Is This Like Class and Object in C++?

No—a node is not a "class" and an action is not an "object" instantiated from it. In C++, an action is not an instance of a node; rather, a node **creates** or **uses** an action server or action client object (such as `rclcpp_action::Server<T>` or `rclcpp_action::Client<T>`).

A closer C++ analogy compares **how you write a node** to **how you run it**:

- **Node class definition (`class PlannerNode : public rclcpp::Node`) ≈ C++ class:** Defines the blueprint—member variables, callbacks, timers, and action/topic interfaces.
- **Running node instance (`std::make_shared<PlannerNode>(...)` or component instance) ≈ C++ object:** A concrete instance in memory with its own node name, namespace, parameters, and state. You can even instantiate the same node class multiple times with different names/namespaces (for instance, `cam_left` and `cam_right`).
- **Action (`NavigateToPose` + `rclcpp_action::Server` / `Client`) ≈ Method/RPC contract with progress events:** More like a typed task interface (defined in an `.action` file) backed by server/client helper objects inside nodes, rather than an "object" created _out of_ a node.

## Action Type Mapping (`Goal`, `Feedback`, `Result`)

Given an action type `ActionT` (such as `Fibonacci`):

- **`ActionT::Goal`**: The input payload sent from client to server when requesting execution (for example, `order` count).
- **`ActionT::Feedback`**: Periodic progress updates published by the server back to the client while the goal runs (for example, partial `sequence`).
- **`ActionT::Result`**: The final outcome payload returned once the goal succeeds, aborts, or is canceled (for example, full `sequence`).
- **`rclcpp_action::ServerGoalHandle<ActionT>`**: Represents one active goal execution on the server—used to inspect cancellation requests, publish feedback (`publish_feedback`), and transition terminal state (`succeed`, `canceled`, `abort`).
- **`rclcpp_action::ClientGoalHandle<ActionT>`**: Represents one accepted goal on the client—used to request cancellation (`async_cancel_goal`) and await the result (`async_get_result`).

## Server-Side Callbacks (`rclcpp_action::create_server`)

An action server registers three callbacks when created on an `rclcpp::Node`:

1. **Goal callback (`handle_goal`)** — receives `(uuid, std::shared_ptr<const ActionT::Goal> goal)` and returns `rclcpp_action::GoalResponse` (`ACCEPT_AND_EXECUTE`, `ACCEPT_AND_DEFER`, or `REJECT`).
    
2. **Cancel callback (`handle_cancel`)** — receives `(std::shared_ptr<GoalHandle> goal_handle)` when a client asks to cancel and returns `rclcpp_action::CancelResponse` (`ACCEPT` or `REJECT`).
    
3. **Accepted callback (`handle_accepted`)** — receives `(std::shared_ptr<GoalHandle> goal_handle)` after goal acceptance; typically dispatches execution (often to a dedicated thread or callback group) so heavy loops do not block executor threads. Inside that execution path, the server constructs `std::make_shared<ActionT::Feedback>()`, calls `goal_handle->publish_feedback(feedback)`, and finishes with `goal_handle->succeed(result)`, `goal_handle->canceled(result)`, or `goal_handle->abort(result)`.
    

## Client-Side Callbacks (`rclcpp_action::create_client`)

An action client sends a `typename ClientT::SendGoalOptions` struct containing three callbacks alongside the `ActionT::Goal` payload:


1. **Goal response callback (`goal_response_callback`)** — receives `std::shared_ptr<GoalHandle>` (which is `nullptr` if rejected) once the server decides whether to accept the goal.
    
2. **Feedback callback (`feedback_callback`)** — receives `(std::shared_ptr<GoalHandle>, std::shared_ptr<const ActionT::Feedback> feedback)` each time the server publishes progress.
    
3. **Result callback (`result_callback`)** — receives `const typename GoalHandle::WrappedResult & result`, containing `result.code` (`SUCCEEDED`, `CANCELED`, or `ABORTED`) and `result.result` (`std::shared_ptr<const ActionT::Result>`).
    

## Minimal `rclcpp_action` Example


```C++
#include <memory>
#include <thread>
#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using Fibonacci = example_interfaces::action::Fibonacci;
using GoalHandleFibonacci = rclcpp_action::ServerGoalHandle<Fibonacci>;

class WorkerNode : public rclcpp::Node {
public:
  WorkerNode() : Node("fibonacci_worker") {
    server_ = rclcpp_action::create_server<Fibonacci>(
        this, "fibonacci",
        std::bind(&WorkerNode::on_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&WorkerNode::on_cancel, this, std::placeholders::_1),
        std::bind(&WorkerNode::on_accepted, this, std::placeholders::_1));
  }

private:
  rclcpp_action::Server<Fibonacci>::SharedPtr server_;

  rclcpp_action::GoalResponse on_goal(
      const rclcpp_action::GoalUUID &,
      std::shared_ptr<const Fibonacci::Goal> goal) {
    if (goal->order < 0) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse on_cancel(std::shared_ptr<GoalHandleFibonacci>) {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void on_accepted(const std::shared_ptr<GoalHandleFibonacci> goal_handle) {
    std::thread([goal_handle]() {
      auto feedback = std::make_shared<Fibonacci::Feedback>();
      auto result = std::make_shared<Fibonacci::Result>();
      auto & seq = feedback->sequence;
      seq = {0, 1};

      for (int i = 2; i <= goal_handle->get_goal()->order && rclcpp::ok(); ++i) {
        if (goal_handle->is_canceling()) {
          result->sequence = seq;
          goal_handle->canceled(result);
          return;
        }
        seq.push_back(seq[i - 1] + seq[i - 2]);
        goal_handle->publish_feedback(feedback);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }

      if (rclcpp::ok()) {
        result->sequence = seq;
        goal_handle->succeed(result);
      }
    }).detach();
  }
};
```

On the client side, you populate `SendGoalOptions`:

```C++
rclcpp_action::Client<Fibonacci>::SendGoalOptions options;
options.goal_response_callback = [](auto goal_handle) {
  if (!goal_handle) {
    RCLCPP_WARN(rclcpp::get_logger("client"), "Goal rejected");
  }
};
options.feedback_callback = [](auto, std::shared_ptr<const Fibonacci::Feedback> fb) {
  RCLCPP_INFO(rclcpp::get_logger("client"), "Steps completed: %zu", fb->sequence.size());
};
options.result_callback = [](const GoalHandleFibonacci::WrappedResult & res) {
  if (res.code == rclcpp_action::ResultCode::SUCCEEDED) {
    RCLCPP_INFO(rclcpp::get_logger("client"), "Final length: %zu", res.result->sequence.size());
  }
};
```