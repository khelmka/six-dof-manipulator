# six-dof-manipulator

This repository contains an interface for controlling both a virtual (via OpenSceneGraph) and physical (via Arduino) 3D n-dof manipulator. This reposity also provides controls for running a Probabilistic Roadmap Method (PRM) on the virtual manipulator.

The Arduino firmware used for controlling the physical manipulator is included in `/firmware/firmware.ino`.

## Features
A set of features is listed below:

1. Inverse kinematics solutions
    1. Forward Elbow Up
    2. Forward Elbow Down
    3. Behind Elbow Up
    4. Behind Elbow Down

2. Virtual Manipulator Control
    1. 3D graphics via by OpenSceneGraph
    2. Camera-facing, joint-local coordinate axes
    3. 1-1 digital twin representation of physical manipulator
    4. Control end effector position via Cartesian or Cylindrical coordinates and choose an IK solution
    5. Quick visualization and listing of all Denavit-Hartenberg convention parameters

3. Physical Manipulator Control
    1. Control end effector in realtime over serial communication
    2. Joint angles and IK calculated in desktop software and sent to Arduino via 8-byte command for low-overhead controls

4. Probabilistic Roadmap Method
    1. Provides thread pool for rapid PRM step task completion
    2. PRM split into 5 easy to control steps
    3. Provides slider for stepping through final A* traversal path
    4. Provide virtual manipulator visualization of each step in the final PRM path

## Building
To build from source, you will need CMake version > 3.10, a C++20 compatable compiler, and Microsoft vcpkg. You will also need to install OpenSceneGraph using your package manager. 

Run the following set of commands to build and run the program:
```sh
cd six-dof-manipulator

git submodule update --init

mkdir build
cmake --preset default
cmake --build build
```

To run the program with all defaults:
```sh
cd build
./ikc.exe
```

## Command Line
The following option are available for control via the command line.
```sh
--port | -P <std::string> # set the serial port for controlling the physical manipulator
--dof <int>               # set the number of degrees of freedom for the manipulator
```

