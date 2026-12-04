# Build and run

## Jazzy workspace

Use Ubuntu 24.04 with [ROS 2 Jazzy](https://repo.test.ros2.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
and the ROS development tools, including `rosdep`, `colcon`, and `vcs`.
Initialize and update rosdep before building a new workspace.

From an empty directory:

```bash
mkdir -p swerve_ws/src
cd swerve_ws
git clone https://github.com/zz990099/swerve_mppi.git src/swerve_mppi
vcs import --input src/swerve_mppi/dependencies.repos src
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --packages-up-to swerve_mppi_ros --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch swerve_mppi_ros demo.launch.py headless:=true
```

The demo launches the Harmonic chassis and configures the Nav2 controller
server with the MPPI plugin. Check the launch output for a successful chassis
spawn, controller configuration, and activation. Run the [short FollowPath
test](VALIDATION.md#physical-trajectory-recordings-32-cases-one-round) to
exercise the active plugin with a goal. Use a fresh simulation for each run.

## Standalone C++ core

From the root of a workspace with the same two repositories imported, build
and install the chassis core first. Both builds work in a shell without ROS.

```bash
cmake -S src/swerve_gazebo_sim/swerve_chassis_core -B build-chassis \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PWD/install-chassis"
cmake --build build-chassis --parallel
cmake --install build-chassis
cmake -S src/swerve_mppi/swerve_mppi_core -B build-mppi \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$PWD/install-chassis"
cmake --build build-mppi --parallel
ctest --test-dir build-mppi --output-on-failure
cmake --install build-mppi --prefix "$PWD/install-mppi"
```

An external CMake project uses `find_package(swerve_mppi_core CONFIG REQUIRED)`
and links `swerve_mppi::core`. Provide both installation prefixes to the
consumer. The installed-consumer test exercises this contract.
