#include <gmapping/grid/map_serializer.h>
#include <gmapping/scanmatcher/smmap.h>
#include <iostream>
#include <cmath>
#include <cstdlib>

using namespace GMapping;

/**
 * @brief Test program for MapSerializer
 *
 * Creates a test map, saves it, loads it back, and verifies data integrity.
 */

// Helper function to populate a map with test data
void createTestMap(ScanMatcherMap& map) {
    std::cout << "\n=== Creating Test Map ===" << std::endl;

    // Simulate a simple room with obstacles
    // Add some occupied cells in a rectangular pattern
    for (double x = -2.0; x <= 2.0; x += 0.1) {
        for (double y = -2.0; y <= 2.0; y += 0.1) {
            Point p(x, y);
            IntPoint ip = map.world2map(p);

            if (!map.isInside(ip)) {
                continue;
            }

            PointAccumulator& cell = map.cell(ip);

            // Create walls at boundaries
            if (std::abs(x - 2.0) < 0.15 || std::abs(x + 2.0) < 0.15 ||
                std::abs(y - 2.0) < 0.15 || std::abs(y + 2.0) < 0.15) {
                // Occupied cell (wall)
                cell.update(true, p);  // Hit
                cell.update(true, p);  // Multiple hits
                cell.update(true, p);
            } else if (std::abs(x) < 0.2 && std::abs(y) < 0.2) {
                // Occupied cell (obstacle in center)
                cell.update(true, p);
                cell.update(true, p);
            } else {
                // Free space
                cell.update(false, p);  // Miss
                cell.update(false, p);
                cell.update(false, p);
            }
        }
    }

    std::cout << "Test map created with simulated room and obstacles" << std::endl;
}

// Helper function to verify two maps are identical
bool compareMaps(const ScanMatcherMap& map1, const ScanMatcherMap& map2) {
    std::cout << "\n=== Comparing Maps ===" << std::endl;

    // Check dimensions
    if (map1.getMapSizeX() != map2.getMapSizeX() ||
        map1.getMapSizeY() != map2.getMapSizeY()) {
        std::cerr << "ERROR: Map dimensions don't match!" << std::endl;
        std::cerr << "  Map1: " << map1.getMapSizeX() << "x" << map1.getMapSizeY() << std::endl;
        std::cerr << "  Map2: " << map2.getMapSizeX() << "x" << map2.getMapSizeY() << std::endl;
        return false;
    }

    // Check resolution
    if (std::abs(map1.getDelta() - map2.getDelta()) > 1e-6) {
        std::cerr << "ERROR: Map resolutions don't match!" << std::endl;
        std::cerr << "  Map1: " << map1.getDelta() << std::endl;
        std::cerr << "  Map2: " << map2.getDelta() << std::endl;
        return false;
    }

    // Check center
    if (std::abs(map1.getCenter().x - map2.getCenter().x) > 1e-6 ||
        std::abs(map1.getCenter().y - map2.getCenter().y) > 1e-6) {
        std::cerr << "ERROR: Map centers don't match!" << std::endl;
        std::cerr << "  Map1 center: (" << map1.getCenter().x << ", " << map1.getCenter().y << ")" << std::endl;
        std::cerr << "  Map2 center: (" << map2.getCenter().x << ", " << map2.getCenter().y << ")" << std::endl;
        return false;
    }

    // Check cell data for allocated patches
    int cells_checked = 0;
    int cells_matched = 0;

    for (int x = 0; x < map1.getMapSizeX(); x++) {
        for (int y = 0; y < map1.getMapSizeY(); y++) {
            IntPoint p(x, y);

            bool allocated1 = map1.storage().isAllocated(p);
            bool allocated2 = map2.storage().isAllocated(p);

            if (allocated1 != allocated2) {
                std::cerr << "ERROR: Allocation mismatch at (" << x << ", " << y << ")" << std::endl;
                std::cerr << "  Map1 allocated: " << allocated1 << std::endl;
                std::cerr << "  Map2 allocated: " << allocated2 << std::endl;
                return false;
            }

            if (allocated1) {
                cells_checked++;
                const PointAccumulator& cell1 = map1.cell(p);
                const PointAccumulator& cell2 = map2.cell(p);

                // Compare cell data
                if (std::abs(cell1.acc.x - cell2.acc.x) > 1e-5 ||
                    std::abs(cell1.acc.y - cell2.acc.y) > 1e-5 ||
                    cell1.n != cell2.n ||
                    cell1.visits != cell2.visits) {
                    std::cerr << "ERROR: Cell data mismatch at (" << x << ", " << y << ")" << std::endl;
                    std::cerr << "  Map1: acc=(" << cell1.acc.x << "," << cell1.acc.y
                              << ") n=" << cell1.n << " visits=" << cell1.visits << std::endl;
                    std::cerr << "  Map2: acc=(" << cell2.acc.x << "," << cell2.acc.y
                              << ") n=" << cell2.n << " visits=" << cell2.visits << std::endl;
                    return false;
                }
                cells_matched++;
            }
        }
    }

    std::cout << "SUCCESS: Maps are identical!" << std::endl;
    std::cout << "  Cells checked: " << cells_checked << std::endl;
    std::cout << "  Cells matched: " << cells_matched << std::endl;

    return true;
}

int main(int argc, char** argv) {
    std::cout << "==================================================" << std::endl;
    std::cout << "       MapSerializer Test Program" << std::endl;
    std::cout << "==================================================" << std::endl;

    // Test parameters
    const std::string test_filename = "/tmp/test_map.gmap";
    const double resolution = 0.05;  // 5cm per cell
    const double map_size = 10.0;    // 10m x 10m map
    const Point center(0.0, 0.0);

    // Create original map
    std::cout << "\n--- Step 1: Create Test Map ---" << std::endl;
    ScanMatcherMap original_map(center, map_size, map_size, resolution);
    createTestMap(original_map);

    std::cout << "\nOriginal map properties:" << std::endl;
    std::cout << "  Size: " << original_map.getMapSizeX() << "x"
              << original_map.getMapSizeY() << " cells" << std::endl;
    std::cout << "  Resolution: " << original_map.getDelta() << " m/cell" << std::endl;
    std::cout << "  Center: (" << original_map.getCenter().x << ", "
              << original_map.getCenter().y << ")" << std::endl;

    // Save map
    std::cout << "\n--- Step 2: Save Map to Disk ---" << std::endl;
    if (!MapSerializer::saveMap(original_map, test_filename)) {
        std::cerr << "FAILED: Could not save map" << std::endl;
        return 1;
    }

    // Test metadata retrieval
    std::cout << "\n--- Step 3: Read Map Metadata ---" << std::endl;
    MapSerializer::MapMetadata metadata;
    if (!MapSerializer::getMapMetadata(test_filename, metadata)) {
        std::cerr << "FAILED: Could not read metadata" << std::endl;
        return 1;
    }
    std::cout << "Metadata retrieved successfully:" << std::endl;
    std::cout << "  Map size: " << metadata.map_size_x << "x" << metadata.map_size_y << std::endl;
    std::cout << "  Resolution: " << metadata.delta << " m/cell" << std::endl;
    std::cout << "  Center: (" << metadata.center_x << ", " << metadata.center_y << ")" << std::endl;
    std::cout << "  Patches: " << metadata.num_patches << std::endl;

    // Load map
    std::cout << "\n--- Step 4: Load Map from Disk ---" << std::endl;
    ScanMatcherMap loaded_map(center, 1.0, 1.0, resolution); // Dummy initialization
    if (!MapSerializer::loadMap(loaded_map, test_filename)) {
        std::cerr << "FAILED: Could not load map" << std::endl;
        return 1;
    }

    // Verify loaded map
    std::cout << "\n--- Step 5: Verify Map Integrity ---" << std::endl;
    if (!compareMaps(original_map, loaded_map)) {
        std::cerr << "FAILED: Maps do not match!" << std::endl;
        return 1;
    }

    // Test with particle initialization
    std::cout << "\n--- Step 6: Test Particle Initialization ---" << std::endl;
    struct TestParticle {
        ScanMatcherMap map;
        OrientedPoint pose;
        double weight;

        TestParticle(const ScanMatcherMap& m) : map(m), pose(0, 0, 0), weight(1.0) {
            std::cout << "Particle initialized with loaded map" << std::endl;
        }
    };

    TestParticle particle(loaded_map);
    std::cout << "Particle map size: " << particle.map.getMapSizeX() << "x"
              << particle.map.getMapSizeY() << std::endl;

    // Verify particle map matches original
    if (!compareMaps(original_map, particle.map)) {
        std::cerr << "FAILED: Particle map does not match original!" << std::endl;
        return 1;
    }

    std::cout << "\n==================================================" << std::endl;
    std::cout << "       ALL TESTS PASSED!" << std::endl;
    std::cout << "==================================================" << std::endl;
    std::cout << "\nTest file saved at: " << test_filename << std::endl;
    std::cout << "You can use this file to initialize particles in your SLAM system." << std::endl;

    return 0;
}
