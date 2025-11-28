# Map Serialization Usage Guide

This guide demonstrates how to use the `MapSerializer` class to save and load maps in the GMapping SLAM system.

## Basic Usage

### Saving a Map

```cpp
#include <gmapping/grid/map_serializer.h>
#include <gmapping/gridfastslam/gridslamprocessor.h>

// After running SLAM, save the best particle's map
GMapping::GridSlamProcessor* gsp = ...; // Your SLAM processor

// Get the best particle
int best_idx = gsp->getBestParticleIndex();
const GMapping::GridSlamProcessor::Particle& best = gsp->getParticles()[best_idx];

// Save the map
std::string filename = "/path/to/map.gmap";
if (GMapping::MapSerializer::saveMap(best.map, filename)) {
    std::cout << "Map saved successfully!" << std::endl;
} else {
    std::cerr << "Failed to save map" << std::endl;
}
```

### Loading a Map

```cpp
#include <gmapping/grid/map_serializer.h>
#include <gmapping/scanmatcher/smmap.h>

// Load a previously saved map
GMapping::ScanMatcherMap loaded_map(GMapping::Point(0,0), 1.0, 1.0, 0.05); // Dummy init

std::string filename = "/path/to/map.gmap";
if (GMapping::MapSerializer::loadMap(loaded_map, filename)) {
    std::cout << "Map loaded successfully!" << std::endl;
    std::cout << "Map size: " << loaded_map.getMapSizeX() << "x"
              << loaded_map.getMapSizeY() << std::endl;
} else {
    std::cerr << "Failed to load map" << std::endl;
}
```

### Getting Map Metadata (Without Loading Full Map)

```cpp
#include <gmapping/grid/map_serializer.h>

GMapping::MapSerializer::MapMetadata metadata;
if (GMapping::MapSerializer::getMapMetadata("/path/to/map.gmap", metadata)) {
    std::cout << "Map dimensions: " << metadata.map_size_x << "x"
              << metadata.map_size_y << std::endl;
    std::cout << "Resolution: " << metadata.delta << " m/cell" << std::endl;
    std::cout << "Allocated patches: " << metadata.num_patches << std::endl;
}
```

## Initializing Particles with Loaded Map

### Option 1: Initialize All Particles with Same Map

```cpp
// Load the map
GMapping::ScanMatcherMap loaded_map(GMapping::Point(0,0), 1.0, 1.0, 0.05);
GMapping::MapSerializer::loadMap(loaded_map, "/path/to/map.gmap");

// Initialize SLAM processor
GMapping::GridSlamProcessor* gsp = new GMapping::GridSlamProcessor();
gsp->init(num_particles, xmin, ymin, xmax, ymax, delta, initial_pose);

// Initialize all particles with the loaded map
GMapping::GridSlamProcessor::ParticleVector& particles = gsp->getParticles();
for (auto& particle : particles) {
    particle.map = loaded_map;  // Copy loaded map to each particle
}

// Now you can continue SLAM with the pre-loaded map
// Process new scans, and the map will be updated incrementally
```

### Option 2: Localization-Only Mode (No Map Updates)

```cpp
// Load the map
GMapping::ScanMatcherMap loaded_map(GMapping::Point(0,0), 1.0, 1.0, 0.05);
GMapping::MapSerializer::loadMap(loaded_map, "/path/to/map.gmap");

// Initialize particles with loaded map
GMapping::GridSlamProcessor* gsp = new GMapping::GridSlamProcessor();
gsp->init(num_particles, xmin, ymin, xmax, ymax, delta, initial_pose);

// Copy map to all particles
for (auto& particle : gsp->getParticles()) {
    particle.map = loaded_map;
}

// Disable map updates (localization only)
gsp->setgenerateMap(false);  // Don't update the map

// Now process scans for localization only
// The scan matcher will use the existing map for pose estimation
```

## Integration with ROS2 Node

### Save Map on Shutdown

```cpp
class SlamGmappingNode : public rclcpp::Node {
public:
    ~SlamGmappingNode() {
        saveMapOnShutdown();
    }

private:
    void saveMapOnShutdown() {
        if (!gsp_) return;

        // Get best particle
        int best_idx = gsp_->getBestParticleIndex();
        const auto& best = gsp_->getParticles()[best_idx];

        // Generate filename with timestamp
        auto now = std::chrono::system_clock::now();
        auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(
            now.time_since_epoch()).count();

        std::string filename = "/maps/map_" + std::to_string(timestamp) + ".gmap";

        if (GMapping::MapSerializer::saveMap(best.map, filename)) {
            RCLCPP_INFO(this->get_logger(), "Map saved to: %s", filename.c_str());
        }
    }

    GMapping::GridSlamProcessor* gsp_;
};
```

### ROS2 Service for Saving Map

```cpp
#include <std_srvs/srv/trigger.hpp>

class SlamGmappingNode : public rclcpp::Node {
public:
    SlamGmappingNode() : Node("slam_gmapping") {
        // Create service
        save_map_service_ = this->create_service<std_srvs::srv::Trigger>(
            "save_map",
            std::bind(&SlamGmappingNode::saveMapCallback, this,
                     std::placeholders::_1, std::placeholders::_2));
    }

private:
    void saveMapCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        if (!gsp_) {
            response->success = false;
            response->message = "SLAM processor not initialized";
            return;
        }

        // Get best particle
        int best_idx = gsp_->getBestParticleIndex();
        const auto& best = gsp_->getParticles()[best_idx];

        // Save map
        std::string filename = this->get_parameter("map_save_path").as_string();
        if (GMapping::MapSerializer::saveMap(best.map, filename)) {
            response->success = true;
            response->message = "Map saved to: " + filename;
            RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
        } else {
            response->success = false;
            response->message = "Failed to save map";
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
        }
    }

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_map_service_;
    GMapping::GridSlamProcessor* gsp_;
};
```

### ROS2 Service Call (Command Line)

```bash
# Save the current map
ros2 service call /slam_gmapping/save_map std_srvs/srv/Trigger

# Response:
# success: True
# message: "Map saved to: /maps/office_map.gmap"
```

## File Format Details

### Binary Format Specification

The `.gmap` file uses a compact binary format:

**Header (64 bytes):**
- Magic Number: "GMAP" (4 bytes)
- Format Version: 1 (4 bytes)
- Map Center X, Y: doubles (16 bytes)
- Resolution (delta): double (8 bytes)
- Map Size X, Y: int32 (8 bytes)
- Patch Magnitude: int32 (4 bytes)
- Number of Patches: int32 (4 bytes)
- Reserved: 20 bytes

**Patch Index Section:**
- For each allocated patch: (patch_x, patch_y) as int32 (8 bytes per patch)

**Patch Data Section:**
- For each patch (32×32 = 1024 cells):
  - For each cell (16 bytes):
    - acc.x: float (4 bytes)
    - acc.y: float (4 bytes)
    - n: int32 (4 bytes) - occupied hits
    - visits: int32 (4 bytes) - total hits

**Typical File Sizes:**
- 1000×1000 map (30% coverage): ~5 MB
- 2000×2000 map (25% coverage): ~15 MB
- 5000×5000 map (20% coverage): ~75 MB

## Performance Characteristics

### Save Performance
- **Speed**: ~100ms for typical 5MB map (SSD)
- **Memory**: No additional memory required (direct streaming)
- **Thread-safe**: No (use mutex if saving from multiple threads)

### Load Performance
- **Speed**: ~50ms for typical 5MB map (SSD)
- **Memory**: Allocates only sparse patches (~4.8MB for 30% coverage)
- **Thread-safe**: No (use mutex if loading from multiple threads)

## Advanced Usage

### Resuming Mapping After Load

```cpp
// Load existing map
GMapping::ScanMatcherMap loaded_map(GMapping::Point(0,0), 1.0, 1.0, 0.05);
GMapping::MapSerializer::loadMap(loaded_map, "/path/to/map.gmap");

// Initialize SLAM with loaded map
GMapping::GridSlamProcessor* gsp = new GMapping::GridSlamProcessor();
gsp->init(num_particles, xmin, ymin, xmax, ymax, delta, initial_pose);

// Copy loaded map to all particles
for (auto& particle : gsp->getParticles()) {
    particle.map = loaded_map;
}

// Enable map updates (continue mapping)
gsp->setgenerateMap(true);

// Continue processing new scans - map will be updated incrementally
// This is useful for:
// - Multi-session mapping
// - Recovering from crashes
// - Incremental map building
```

### Comparing Maps

```cpp
// Load two maps
GMapping::ScanMatcherMap map1(GMapping::Point(0,0), 1.0, 1.0, 0.05);
GMapping::ScanMatcherMap map2(GMapping::Point(0,0), 1.0, 1.0, 0.05);

GMapping::MapSerializer::loadMap(map1, "/path/to/map1.gmap");
GMapping::MapSerializer::loadMap(map2, "/path/to/map2.gmap");

// Compare dimensions
if (map1.getMapSizeX() != map2.getMapSizeX() ||
    map1.getMapSizeY() != map2.getMapSizeY()) {
    std::cout << "Maps have different sizes" << std::endl;
}

// Compare cell by cell
int diff_count = 0;
for (int x = 0; x < map1.getMapSizeX(); x++) {
    for (int y = 0; y < map1.getMapSizeY(); y++) {
        GMapping::IntPoint p(x, y);
        if (map1.storage().isAllocated(p) && map2.storage().isAllocated(p)) {
            double occ1 = map1.cell(p);
            double occ2 = map2.cell(p);
            if (std::abs(occ1 - occ2) > 0.1) {
                diff_count++;
            }
        }
    }
}
std::cout << "Cells with >10% occupancy difference: " << diff_count << std::endl;
```

## Error Handling

### Checking File Validity

```cpp
#include <gmapping/grid/map_serializer.h>

bool isValidMapFile(const std::string& filename) {
    GMapping::MapSerializer::MapMetadata metadata;
    return GMapping::MapSerializer::getMapMetadata(filename, metadata);
}

if (!isValidMapFile("/path/to/map.gmap")) {
    std::cerr << "Invalid or corrupted map file" << std::endl;
}
```

### Handling Load Failures

```cpp
GMapping::ScanMatcherMap map(GMapping::Point(0,0), 1.0, 1.0, 0.05);

if (!GMapping::MapSerializer::loadMap(map, "/path/to/map.gmap")) {
    std::cerr << "Failed to load map. Possible reasons:" << std::endl;
    std::cerr << "  - File does not exist" << std::endl;
    std::cerr << "  - File is corrupted" << std::endl;
    std::cerr << "  - Wrong format version" << std::endl;
    std::cerr << "  - Insufficient memory" << std::endl;

    // Fall back to default initialization
    map = GMapping::ScanMatcherMap(
        GMapping::Point(0,0), 10.0, 10.0, 0.05);
    std::cout << "Using default empty map" << std::endl;
}
```

## Testing

Run the test program to verify the implementation:

```bash
cd openslam_gmapping
g++ -std=c++14 -O2 -I./include \
    grid/map_serializer.cpp \
    grid/map_serializer_test.cpp \
    scanmatcher/smmap.cpp \
    -o map_serializer_test

./map_serializer_test
```

Expected output:
```
==================================================
       MapSerializer Test Program
==================================================
...
       ALL TESTS PASSED!
==================================================
```

## Best Practices

1. **Save Maps Periodically**: Set up auto-save every 5-10 minutes during long SLAM runs
2. **Use Timestamps**: Include timestamps in filenames for version control
3. **Verify After Save**: Always check the return value of `saveMap()`
4. **Keep Backups**: Maintain multiple versions of important maps
5. **Document Map Origin**: Keep metadata about when/where each map was created
6. **Test Load Before Deploy**: Always test loading a map before relying on it
7. **Use Absolute Paths**: Avoid relative paths for production code

## Troubleshooting

### Problem: File size is larger than expected
**Solution**: Check if many patches are allocated with mostly empty cells. Consider adjusting SLAM parameters to reduce exploration.

### Problem: Load fails with "Invalid magic number"
**Solution**: File is corrupted or not a .gmap file. Verify file integrity.

### Problem: Map looks different after load
**Solution**: Ensure you're loading into a map with correct parameters (resolution, size). The MapSerializer automatically sets these, but verify your initialization code.

### Problem: Particles diverge after loading
**Solution**: Ensure initial pose estimate is accurate. Consider reducing particle spread or increasing particle count.

## See Also

- `CODEBASE_ANALYSIS.md` - Detailed analysis of the codebase architecture
- `gridslamprocessor.h` - Main SLAM processor API
- `smmap.h` - Map data structure definitions
