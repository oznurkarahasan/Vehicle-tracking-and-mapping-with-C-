# GPS-Based Vehicle Tracking and Mapping System

This project is an advanced system for vehicle tracking and mapping using GPS data. It features real-time location tracking, route planning, and data analysis capabilities.

## Features

- Real-time GPS location tracking
- Position data refinement using Kalman filter
- Shortest path planning with A\* algorithm
- Grid-based coverage area analysis
- Data storage and management with SQLite database
- OpenCV-based visualization interface
- Drone integration via MAVLink protocol

## Requirements

- CMake (version 3.10 or higher)
- C++17 compatible compiler
- OpenCV library
- Eigen3 library
- SQLite3 library
- pthread library

## Installation

### For Linux

1. Install the required libraries:

```bash
sudo apt-get update
sudo apt-get install -y cmake libopencv-dev libeigen3-dev libsqlite3-dev build-essential
```

2. Clone and build the project:

```bash
git clone https://github.com/oznurkarahasan/Vehicle-tracking-and-mapping-with-C-.git
cd Vehicle-tracking-and-mapping-with-C
cd aractakip
mkdir build
cd build
cmake ..
make
```

### For Windows

1. Prepare the development environment:
   - Visual Studio 2019 or later
   - CMake
   - vcpkg or another package manager to install required libraries

2. Install required libraries using vcpkg:

```powershell
vcpkg install opencv:x64-windows eigen3:x64-windows sqlite3:x64-windows
```

3. Build the project:

```powershell
mkdir build
cd build
cmake -G "Visual Studio 16 2019" -A x64 -DCMAKE_TOOLCHAIN_FILE=[vcpkg-root]/scripts/buildsystems/vcpkg.cmake ..
cmake --build . --config Release
```

## Usage

### Running the Main Application

```bash
# Linux
./mapping_system

# Windows
Release\mapping_system.exe
```

### Command Line Parameters

- `--map`: Path to the map image (default: map.png)
- `--db`: Path to the database file (default: mapping_data.db)
- `--port`: UDP port number (default: 14550)

## Database Structure

The application uses an SQLite database with the following tables:

- `routes`: Contains route information
- `waypoints`: Stores recorded location points
- `grid_coverage`: Contains coverage area scanning information

## Developer Documentation

### Main Components

1. **CoordinateConverter**: Converts between GPS coordinates and pixel coordinates.
2. **MyKalmanFilter**: Applies Kalman filter to refine GPS data.
3. **DatabaseManager**: Manages database operations.
4. **PathPlanner**: Performs route planning using the A\* algorithm.
5. **MappingSystem**: Main class that integrates all components.

### API Integration

The application can receive data from drones using the MAVLink protocol. By default, it listens on UDP port 14550.

## License

This project is licensed under the MIT License. See the `LICENSE` file for more information.

## Contributing

1. Fork the repository (https://github.com/oznurkarahasan/Vehicle-tracking-and-mapping-with-C-/fork)
2. Create a new branch for your feature (`git checkout -b feature/amazing-feature`)
3. Commit your changes (`git commit -m 'Add some amazing feature'`)
4. Push to the branch (`git push origin feature/amazing-feature`)
5. Open a Pull Request

## Contact

Developer: Oznur Karahasan  
Email: [oznurkarahasann@gmail.com]

![Mapping System](docs/image.png)
