#pragma once

#include <cstddef>
#include <filesystem>

namespace ra2
{

    class DiskControl;

    class RetroSerialisation
    {
    public:
        // fallbackFolder is used for the temporary state file when the system has none
        // (Android has no temporary folder by default)
        static size_t getSize(const std::filesystem::path &fallbackFolder);
        static void serialise(
            void *data, size_t size, const std::filesystem::path &fallbackFolder, const DiskControl &diskControl);
        static void deserialise(
            const void *data, size_t size, const std::filesystem::path &fallbackFolder, DiskControl &diskControl);
    };

} // namespace ra2
