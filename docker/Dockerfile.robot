# ─────────────────────────────────────────────────────────────────────────────
# Dockerfile.robot  (Domain 0)
# Robot startup: jsPublisher, robot_state_publisher, voice_query.
# Uses CycloneDDS. Runs on --network host to reach the G1 SDK and
# the UDP multicast mic stream.
# ─────────────────────────────────────────────────────────────────────────────
FROM g1_auto_nav_base:latest

# CycloneDDS for Domain 0 (Unitree SDK uses CycloneDDS)
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV ROS_DOMAIN_ID=0

# unitree_ros2 SDK – install separately per unitree_ros2 instructions.
# The SDK headers/libs must be present at build time.
# Example (adjust path to match your SDK installation):
# COPY unitree_ros2/ /opt/unitree_ros2/
# RUN echo "source /opt/unitree_ros2/setup.bash" >> /etc/bash.bashrc

CMD ["bash", "-c", \
     "source /opt/ros/kilted/setup.bash && \
      source /ws/winter/install/setup.bash && \
      ros2 launch g1_bridge g1_startup.launch"]
