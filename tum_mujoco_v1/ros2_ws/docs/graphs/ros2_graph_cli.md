```mermaid
flowchart LR

/supervisor_node[ /supervisor_node ]:::main
/balance_controller_node[ /balance_controller_node ]:::main
/drive_node[ /drive_node ]:::node
/imu_node[ /imu_node ]:::node
/support_wheel_node[ /support_wheel_node ]:::node
/speed_node[ /speed_node ]:::node
/balance_controller_node[ /balance_controller_node ]:::node
/steering_actuator_node[ /steering_actuator_node ]:::node
subgraph ns/drive["/drive"]
/drive/state([ /drive/state<br>std_msgs/msg/String ]):::topic
/drive/speed_setpoint([ /drive/speed_setpoint<br>std_msgs/msg/Float64 ]):::topic
end
subgraph ns/imu["/imu"]
/imu/data([ /imu/data<br>sensor_msgs/msg/Imu ]):::topic
end
subgraph ns/steering["/steering"]
/steering/state([ /steering/state<br>sensor_msgs/msg/JointState ]):::topic
/steering/command([ /steering/command<br>std_msgs/msg/Float64 ]):::topic
end
subgraph ns/support_wheel["/support_wheel"]
/support_wheel/state([ /support_wheel/state<br>std_msgs/msg/String ]):::topic
/support_wheel/command([ /support_wheel/command<br>std_msgs/msg/String ]):::topic
end
subgraph ns/vehicle["/vehicle"]
/vehicle/speed([ /vehicle/speed<br>std_msgs/msg/Float64 ]):::topic
end
subgraph ns/supervisor["/supervisor"]
/supervisor/mode([ /supervisor/mode<br>std_msgs/msg/String ]):::topic
/supervisor/set_mode[/ /supervisor/set_mode<br>std_srvs/srv/Trigger \]:::bugged
end
subgraph ns/balance["/balance"]
/balance/telemetry([ /balance/telemetry<br>std_msgs/msg/Float64MultiArray ]):::bugged
end
/drive/state --> /supervisor_node
/imu/data --> /supervisor_node
/steering/state --> /supervisor_node
/support_wheel/state --> /supervisor_node
/vehicle/speed --> /supervisor_node
/imu/data --> /balance_controller_node
/steering/state --> /balance_controller_node
/supervisor/mode --> /balance_controller_node
/vehicle/speed --> /balance_controller_node
/drive/speed_setpoint --> /drive_node
/support_wheel/command --> /support_wheel_node
/supervisor/mode --> /balance_controller_node
/steering/command --> /steering_actuator_node
/supervisor_node --> /drive/speed_setpoint
/supervisor_node --> /supervisor/mode
/supervisor_node --> /support_wheel/command
/balance_controller_node --> /balance/telemetry
/balance_controller_node --> /steering/command
/drive_node --> /drive/state
/imu_node --> /imu/data
/support_wheel_node --> /support_wheel/state
/speed_node --> /vehicle/speed
/steering_actuator_node --> /steering/state
/supervisor/set_mode o-.-o /supervisor_node



subgraph keys[<b>Keys<b/>]
subgraph nodes[<b><b/>]
topicb((No connected)):::bugged
main_node[main]:::main
end
subgraph connection[<b><b/>]
node1[node1]:::node
node2[node2]:::node
node1 o-.-o|to server| service[/Service<br>service/Type\]:::service
service <-.->|to client| node2
node1 -->|publish| topic([Topic<br>topic/Type]):::topic
topic -->|subscribe| node2
end
end
classDef node opacity:0.9,fill:#2A0,stroke:#391,stroke-width:4px,color:#fff
classDef action opacity:0.9,fill:#66A,stroke:#225,stroke-width:2px,color:#fff
classDef service opacity:0.9,fill:#3B8062,stroke:#3B6062,stroke-width:2px,color:#fff
classDef topic opacity:0.9,fill:#852,stroke:#CCC,stroke-width:2px,color:#fff
classDef main opacity:0.9,fill:#059,stroke:#09F,stroke-width:4px,color:#fff
classDef bugged opacity:0.9,fill:#933,stroke:#800,stroke-width:2px,color:#fff
style keys opacity:0.15,fill:#FFF
style nodes opacity:0.15,fill:#FFF
style connection opacity:0.15,fill:#FFF

```
