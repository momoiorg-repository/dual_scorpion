# Dual Scorpion simulation models

- [with_camera](with_camera/README.md) is the standard model for LeLab, mocopi and new simulator integrations. The [URDF](with_camera/urdf/scorpion.urdf) includes both InnoMaker wrist cameras and all 16 movable joints.
- [default](default/README.md) contains the original camera-free model and the shared assets.

Both folders provide entry points for MuJoCo, Isaac Sim, ROS 2, Genesis, and Gazebo Jetty. Keep both folders together to share the meshes and USD layers. Run `git lfs pull` after cloning to populate the original meshes and USD assets.

The former top-level simulator paths are compatibility symlinks to the original model. Use the paths under `with_camera/` for the current model.
