"""
LLM-driven mission planning infrastructure for the AI Mission Commander chat panel.

This subpackage is intentionally free of any ``rclpy``/ROS 2 import so that it can be
unit-tested on any machine, ROS installed or not. The only file in this package that
knows about ``GCSServerNode`` is :mod:`mission_planner.ros_bridge`; everything else
only depends on plain data (:mod:`mission_planner.schema`) and small abstractions
(:class:`mission_planner.llm_provider.LLMProvider`,
:class:`mission_planner.executor.DroneCommandPort`).

See ``README.md`` in this directory for the SOLID rationale and extension points for
later project phases (object detection, object tracking, autonomous navigation).
"""
