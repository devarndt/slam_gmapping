#include <gmapping/grid/map_serializer.h>
#include <gmapping/grid/map.h>
#include <gmapping/grid/array2d.h>
#include <iostream>
#include <cstring>

namespace GMapping {

bool MapSerializer::saveMap(const ScanMatcherMap& map, const std::string& filename) {
    std::ofstream file(filename.c_str(), std::ios::binary);
    if (!file.is_open()) {
        std::cerr << "MapSerializer::saveMap: Failed to open file for writing: "
                  << filename << std::endl;
        return false;
    }

    // Prepare header
    Header header;
    std::memset(&header, 0, sizeof(Header));

    header.magic = MAGIC_NUMBER;
    header.version = FORMAT_VERSION;
    header.center_x = map.getCenter().x;
    header.center_y = map.getCenter().y;
    header.delta = map.getDelta();
    header.map_size_x = map.getMapSizeX();
    header.map_size_y = map.getMapSizeY();
    header.patch_magnitude = map.storage().getPatchMagnitude();

    // Collect allocated patches
    std::vector<IntPoint> allocated_patches = collectAllocatedPatches(map);
    header.num_patches = static_cast<int32_t>(allocated_patches.size());

    // Write header
    if (!writeHeader(file, header)) {
        std::cerr << "MapSerializer::saveMap: Failed to write header" << std::endl;
        return false;
    }

    // Write patch indices
    for (const auto& patch_idx : allocated_patches) {
        int32_t px = static_cast<int32_t>(patch_idx.x);
        int32_t py = static_cast<int32_t>(patch_idx.y);
        file.write(reinterpret_cast<const char*>(&px), sizeof(int32_t));
        file.write(reinterpret_cast<const char*>(&py), sizeof(int32_t));
        if (!file.good()) {
            std::cerr << "MapSerializer::saveMap: Failed to write patch index" << std::endl;
            return false;
        }
    }

    // Write patch data
    int patch_size = 1 << header.patch_magnitude; // 2^magnitude (typically 32)
    const HierarchicalArray2D<PointAccumulator>& storage = map.storage();

    for (const auto& patch_idx : allocated_patches) {
        int base_x = patch_idx.x * patch_size;
        int base_y = patch_idx.y * patch_size;

        // Write all cells in this patch
        for (int dy = 0; dy < patch_size; dy++) {
            for (int dx = 0; dx < patch_size; dx++) {
                IntPoint cell_pos(base_x + dx, base_y + dy);

                // Get cell data
                const PointAccumulator& cell = storage.cell(cell_pos);

                // Write cell data (16 bytes total)
                file.write(reinterpret_cast<const char*>(&cell.acc.x), sizeof(float));
                file.write(reinterpret_cast<const char*>(&cell.acc.y), sizeof(float));
                file.write(reinterpret_cast<const char*>(&cell.n), sizeof(int));
                file.write(reinterpret_cast<const char*>(&cell.visits), sizeof(int));

                if (!file.good()) {
                    std::cerr << "MapSerializer::saveMap: Failed to write cell data at patch "
                              << patch_idx.x << "," << patch_idx.y << std::endl;
                    return false;
                }
            }
        }
    }

    file.close();

    // Calculate file size for reporting
    std::ifstream check(filename.c_str(), std::ios::binary | std::ios::ate);
    size_t file_size = check.tellg();
    check.close();

    std::cout << "MapSerializer::saveMap: Successfully saved map to " << filename << std::endl;
    std::cout << "  Map size: " << header.map_size_x << "x" << header.map_size_y
              << " cells (" << (header.map_size_x * header.delta) << "x"
              << (header.map_size_y * header.delta) << " meters)" << std::endl;
    std::cout << "  Resolution: " << header.delta << " meters/cell" << std::endl;
    std::cout << "  Allocated patches: " << header.num_patches << std::endl;
    std::cout << "  File size: " << (file_size / 1024.0 / 1024.0) << " MB" << std::endl;

    return true;
}

bool MapSerializer::loadMap(ScanMatcherMap& map, const std::string& filename) {
    std::ifstream file(filename.c_str(), std::ios::binary);
    if (!file.is_open()) {
        std::cerr << "MapSerializer::loadMap: Failed to open file for reading: "
                  << filename << std::endl;
        return false;
    }

    // Read and validate header
    Header header;
    if (!readHeader(file, header)) {
        std::cerr << "MapSerializer::loadMap: Failed to read header" << std::endl;
        return false;
    }

    if (!validateHeader(header)) {
        std::cerr << "MapSerializer::loadMap: Invalid header" << std::endl;
        return false;
    }

    std::cout << "MapSerializer::loadMap: Loading map from " << filename << std::endl;
    std::cout << "  Map size: " << header.map_size_x << "x" << header.map_size_y << " cells" << std::endl;
    std::cout << "  Resolution: " << header.delta << " meters/cell" << std::endl;
    std::cout << "  Patches to load: " << header.num_patches << std::endl;

    // Calculate map bounds from header
    Point center(header.center_x, header.center_y);
    double world_size_x = header.map_size_x * header.delta;
    double world_size_y = header.map_size_y * header.delta;

    // Create new map with correct dimensions
    map = ScanMatcherMap(center, world_size_x, world_size_y, header.delta);

    // Read patch indices
    std::vector<IntPoint> patch_indices(header.num_patches);
    for (int i = 0; i < header.num_patches; i++) {
        int32_t px, py;
        file.read(reinterpret_cast<char*>(&px), sizeof(int32_t));
        file.read(reinterpret_cast<char*>(&py), sizeof(int32_t));
        if (!file.good()) {
            std::cerr << "MapSerializer::loadMap: Failed to read patch index " << i << std::endl;
            return false;
        }
        patch_indices[i] = IntPoint(px, py);
    }

    // Pre-allocate all patches using active area
    HierarchicalArray2D<PointAccumulator>::PointSet active_area;
    for (const auto& p : patch_indices) {
        active_area.insert(p);
    }
    map.storage().setActiveArea(active_area, true); // true = patch coordinates
    map.storage().allocActiveArea();

    // Read patch data
    int patch_size = 1 << header.patch_magnitude;
    HierarchicalArray2D<PointAccumulator>& storage = map.storage();

    for (size_t i = 0; i < patch_indices.size(); i++) {
        const IntPoint& patch_idx = patch_indices[i];
        int base_x = patch_idx.x * patch_size;
        int base_y = patch_idx.y * patch_size;

        // Read all cells in this patch
        for (int dy = 0; dy < patch_size; dy++) {
            for (int dx = 0; dx < patch_size; dx++) {
                IntPoint cell_pos(base_x + dx, base_y + dy);

                // Get reference to cell (patch already allocated)
                PointAccumulator& cell = storage.cell(cell_pos);

                // Read cell data (16 bytes total)
                file.read(reinterpret_cast<char*>(&cell.acc.x), sizeof(float));
                file.read(reinterpret_cast<char*>(&cell.acc.y), sizeof(float));
                file.read(reinterpret_cast<char*>(&cell.n), sizeof(int));
                file.read(reinterpret_cast<char*>(&cell.visits), sizeof(int));

                if (!file.good()) {
                    std::cerr << "MapSerializer::loadMap: Failed to read cell data at patch "
                              << patch_idx.x << "," << patch_idx.y << std::endl;
                    return false;
                }
            }
        }
    }

    file.close();
    std::cout << "MapSerializer::loadMap: Successfully loaded map" << std::endl;
    return true;
}

bool MapSerializer::getMapMetadata(const std::string& filename, MapMetadata& metadata) {
    std::ifstream file(filename.c_str(), std::ios::binary);
    if (!file.is_open()) {
        std::cerr << "MapSerializer::getMapMetadata: Failed to open file: "
                  << filename << std::endl;
        return false;
    }

    Header header;
    if (!readHeader(file, header)) {
        return false;
    }

    if (!validateHeader(header)) {
        return false;
    }

    // Copy header data to metadata
    metadata.center_x = header.center_x;
    metadata.center_y = header.center_y;
    metadata.delta = header.delta;
    metadata.map_size_x = header.map_size_x;
    metadata.map_size_y = header.map_size_y;
    metadata.patch_magnitude = header.patch_magnitude;
    metadata.num_patches = header.num_patches;

    file.close();
    return true;
}

std::vector<IntPoint> MapSerializer::collectAllocatedPatches(const ScanMatcherMap& map) {
    std::vector<IntPoint> patches;
    const HierarchicalArray2D<PointAccumulator>& storage = map.storage();

    // Get map dimensions in patches
    int patch_size = 1 << storage.getPatchMagnitude();
    int num_patches_x = (map.getMapSizeX() + patch_size - 1) / patch_size;
    int num_patches_y = (map.getMapSizeY() + patch_size - 1) / patch_size;

    // Check each potential patch location
    for (int px = 0; px < num_patches_x; px++) {
        for (int py = 0; py < num_patches_y; py++) {
            // Check if this patch has any allocated cells
            int base_x = px * patch_size;
            int base_y = py * patch_size;

            if (storage.isAllocated(base_x, base_y)) {
                patches.push_back(IntPoint(px, py));
            }
        }
    }

    return patches;
}

bool MapSerializer::writeHeader(std::ofstream& file, const Header& header) {
    file.write(reinterpret_cast<const char*>(&header), sizeof(Header));
    return file.good();
}

bool MapSerializer::readHeader(std::ifstream& file, Header& header) {
    file.read(reinterpret_cast<char*>(&header), sizeof(Header));
    return file.good();
}

bool MapSerializer::validateHeader(const Header& header) {
    if (header.magic != MAGIC_NUMBER) {
        std::cerr << "MapSerializer::validateHeader: Invalid magic number: 0x"
                  << std::hex << header.magic << std::dec << std::endl;
        return false;
    }

    if (header.version != FORMAT_VERSION) {
        std::cerr << "MapSerializer::validateHeader: Unsupported format version: "
                  << header.version << " (expected " << FORMAT_VERSION << ")" << std::endl;
        return false;
    }

    if (header.map_size_x <= 0 || header.map_size_y <= 0) {
        std::cerr << "MapSerializer::validateHeader: Invalid map dimensions: "
                  << header.map_size_x << "x" << header.map_size_y << std::endl;
        return false;
    }

    if (header.delta <= 0.0) {
        std::cerr << "MapSerializer::validateHeader: Invalid resolution: "
                  << header.delta << std::endl;
        return false;
    }

    return true;
}

} // namespace GMapping
