# vector_interface

Contains all custom ROS messages for the Autonomous Mowing Robot from Vector Machines.

## Messages

- [ClusteredPointCloud.msg](./msg/ClusteredPointCloud.msg): Contains a point cloud with labled clusters.
- [Mission.msg](./msg/Mission.msg): Contains the mission for the robot to execute. Send from cloud to robot.
- [MissionFeedback.msg](./msg/MissionFeedback.msg): Contains the feedback of the mission execution. Send from robot to cloud.
- [Status.msg](./msg/Status.msg): Contains the status of the robot. Send from robot to cloud.

## Services

- [FromLL.srv](./srv/FromLL.srv): Converts a geographic coordinate (latitude/longitude) to a local map coordinate.
- [FromLLArray.srv](./srv/FromLLArray.srv): Converts an array of geographic coordinates to local map coordinates.
- [SetCameraQuality.srv](./srv/SetCameraQuality.srv): Sets the camera quality profile for front or rear camera.
- [SetDatum.srv](./srv/SetDatum.srv): Sets the datum (reference point) for coordinate transformations.
- [ToLL.srv](./srv/ToLL.srv): Converts a local map coordinate to a geographic coordinate (latitude/longitude).
