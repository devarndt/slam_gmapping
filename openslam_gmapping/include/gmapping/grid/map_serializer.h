#ifndef MAP_SERIALIZER_H
#define MAP_SERIALIZER_H

#include <string>
#include <fstream>
#include <vector>
#include <cstdint>
#include <gmapping/scanmatcher/smmap.h>
#include <gmapping/grid/harray2d.h>
#include <gmapping/utils/point.h>

namespace GMapping {

/**
 * @brief Serializes and deserializes ScanMatcherMap to/from binary files
 *
 * The binary format (.gmap) efficiently stores sparse occupancy grid maps
 * with full fidelity. Only allocated patches are saved to disk.
 *
 * File Format:
 * - Header (64 bytes): metadata including resolution, dimensions, center
 * - Patch Index Section: coordinates of all allocated patches
 * - Patch Data Section: cell data for each allocated patch
 */
class MapSerializer {
public:
    /**
     * @brief Save a ScanMatcherMap to a binary file
     * @param map The map to save
     * @param filename Path to output file (will be overwritten)
     * @return true if successful, false otherwise
     */
    static bool saveMap(const ScanMatcherMap& map, const std::string& filename);

    /**
     * @brief Load a ScanMatcherMap from a binary file
     * @param map Reference to map object to populate
     * @param filename Path to input file
     * @return true if successful, false otherwise
     */
    static bool loadMap(ScanMatcherMap& map, const std::string& filename);

    /**
     * @brief Metadata about a saved map (without loading the full map)
     */
    struct MapMetadata {
        double center_x;
        double center_y;
        double delta;           // Resolution in meters/cell
        int map_size_x;         // Map dimensions in cells
        int map_size_y;
        int patch_magnitude;    // Patch size = 2^magnitude
        int num_patches;        // Number of allocated patches
    };

    /**
     * @brief Get metadata from a map file without loading the full map
     * @param filename Path to input file
     * @param metadata Output metadata structure
     * @return true if successful, false otherwise
     */
    static bool getMapMetadata(const std::string& filename, MapMetadata& metadata);

    // Format version for compatibility checking
    static constexpr uint32_t FORMAT_VERSION = 1;

private:
    static constexpr uint32_t MAGIC_NUMBER = 0x474D4150; // "GMAP" in hex

    /**
     * @brief Binary file header structure (64 bytes)
     */
    struct Header {
        uint32_t magic;          // Magic number for file identification
        uint32_t version;        // Format version
        double center_x;         // Map center X coordinate (world)
        double center_y;         // Map center Y coordinate (world)
        double delta;            // Resolution (meters per cell)
        int32_t map_size_x;      // Map width in cells
        int32_t map_size_y;      // Map height in cells
        int32_t patch_magnitude; // Patch size exponent (default 5 = 32x32)
        int32_t num_patches;     // Number of allocated patches
        uint8_t reserved[20];    // Reserved for future use
    } __attribute__((packed));

    /**
     * @brief Collect all allocated patch indices from a map
     */
    static std::vector<IntPoint> collectAllocatedPatches(const ScanMatcherMap& map);

    /**
     * @brief Write header to output stream
     */
    static bool writeHeader(std::ofstream& file, const Header& header);

    /**
     * @brief Read header from input stream
     */
    static bool readHeader(std::ifstream& file, Header& header);

    /**
     * @brief Validate header for correct magic number and version
     */
    static bool validateHeader(const Header& header);
};

} // namespace GMapping

#endif // MAP_SERIALIZER_H
