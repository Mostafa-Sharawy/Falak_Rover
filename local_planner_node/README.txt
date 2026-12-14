LOCAL PLANNER NODE (Stage 2) - THINGS TO CHANGE ONCE THE OTHER TOPICS ARE KNOWN
File: src/local_planner/local_planner/local_planner_node.py

1. OUTPUT VELOCITY TOPIC: parameter: cmd_vel_topic   (now: /cmd_vel_raw)
   Must be the topic safety_node LISTENS to (Youssef). Never publish to /cmd_vel directly.

2. COURSE-END TOPIC: parameter: course_end_topic (now: /course_end, std_msgs/Bool)
   Must match what mission_bt_node listens to (Sajeda). Change the type too if needed.

3. INPUT SCAN TOPIC: parameter: scan_topic       (now: /scan)
   If scan_filter_node (Zeina) publishes a cleaned scan, use that topic instead.

4. OBSTACLE SOURCE
   Now the node reads the raw scan and adds its own safety margin.
   When obstacle_detector_node (Amena) is ready: check its topic + message type,
   then replace the scan processing inside scan_cb() with its obstacles.

5. LIDAR ORIENTATION
   Code assumes scan angle 0 = robot forward. If the real rover differs, fix it in scan_cb().

6. SIZE AND SPEED
   robot_radius (0.22), safety_margin (0.15), max_speed (0.30), max_turn (1.0).
   Keep below safety_node's speed cap.

7. COURSE END DETECTION (tune in simulation)
   end_free_distance (3.5 m), end_free_time (3.0 s), min_obstacles_before_end (1).

8. LAUNCH
   Add local_planner_node to the launch file in falak_bringup (Amena).

CHANGE A TOPIC WITHOUT EDITING CODE:
   ros2 run local_planner local_planner_node --ros-args -p cmd_vel_topic:=/new_topic
