#include "StdAfx.h"
#include "SaveState.h"

#include "frontends/libretro/serialisation.h"
#include "frontends/libretro/diskcontrol.h"
#include "frontends/libretro/environment.h"

#include <cstdio>
#include <fstream>
#include <filesystem>
#include <system_error>
#include <unistd.h>

namespace
{
    class AutoFile
    {
    public:
        AutoFile(const std::filesystem::path &fallbackFolder);
        ~AutoFile();

        const std::filesystem::path &getFilename() const;

    protected:
        int myFD = -1;
        std::filesystem::path myFilename;
    };

    AutoFile::AutoFile(const std::filesystem::path &fallbackFolder)
    {
        std::error_code error;
        std::filesystem::path folder = std::filesystem::temp_directory_path(error);
        if (error)
        {
            // no temporary folder: the save folder's
            folder = fallbackFolder / "applewin-libretro-tmp";
            std::filesystem::create_directories(folder, error);
        }

        // mkstemp rewrites the Xs in place, so it needs a writable copy of the name
        std::string filename = (folder / "aws.yaml.XXXXXX").string();
        myFD = mkstemp(filename.data());
        if (myFD < 0)
        {
            ra2::log_cb(RETRO_LOG_ERROR, "Cannot create a temporary state file in %s\n", folder.string().c_str());
            throw std::runtime_error("Cannot create temporary file");
        }
        myFilename = filename;
    }

    AutoFile::~AutoFile()
    {
        close(myFD);
        std::error_code error;
        std::filesystem::remove(myFilename, error);
    }

    const std::filesystem::path &AutoFile::getFilename() const
    {
        return myFilename;
    }

    void saveToFile(const std::filesystem::path &filename) // the file exists: AutoFile has created it
    {
        Snapshot_SetFilename(filename.string());
        Snapshot_SaveState();
    }

} // namespace

namespace ra2
{

    size_t RetroSerialisation::getSize(const std::filesystem::path &fallbackFolder)
    {
        AutoFile autoFile(fallbackFolder);
        const std::filesystem::path &filename = autoFile.getFilename();
        saveToFile(filename);
        std::ifstream ifs(filename, std::ios::binary | std::ios::ate);
        if (!ifs)
        {
            throw std::runtime_error("Cannot read the temporary state file");
        }
        const std::streamoff end = ifs.tellg();
        if (end < 0)
        {
            throw std::runtime_error("Cannot measure the temporary state file");
        }

        // we add a buffer to include a few things
        // DiscControl images
        // various sizes
        // small variations in AW yaml format
        const size_t buffer = 4096;
        return size_t(end) + buffer;
    }

    void RetroSerialisation::serialise(
        void *data, size_t size, const std::filesystem::path &fallbackFolder, const DiskControl &diskControl)
    {
        Buffer buffer(reinterpret_cast<char *>(data), size);
        diskControl.serialise(buffer);

        AutoFile autoFile(fallbackFolder);
        const std::filesystem::path &filename = autoFile.getFilename();
        saveToFile(filename);
        std::ifstream ifs(filename, std::ios::binary | std::ios::ate);
        if (!ifs)
        {
            throw std::runtime_error("Cannot read the temporary state file");
        }
        const std::streamoff end = ifs.tellg();
        if (end < 0)
        {
            throw std::runtime_error("Cannot measure the temporary state file");
        }
        buffer.get<size_t>() = size_t(end);

        char *begin, *endPtr;
        buffer.get(size_t(end), begin, endPtr);

        ifs.seekg(0, std::ios::beg);
        ifs.read(begin, endPtr - begin);
    }

    void RetroSerialisation::deserialise(
        const void *data, size_t size, const std::filesystem::path &fallbackFolder, DiskControl &diskControl)
    {
        Buffer buffer(reinterpret_cast<const char *>(data), size);
        diskControl.deserialise(buffer);

        const size_t fileSize = buffer.get<size_t const>();

        AutoFile autoFile(fallbackFolder);
        const std::filesystem::path &filename = autoFile.getFilename();
        // do not remove the {} scope below! it ensures the file is flushed
        {
            char const *begin, *end;
            buffer.get(fileSize, begin, end);
            std::ofstream ofs(filename, std::ios::binary);
            ofs.write(begin, end - begin);
            if (!ofs)
            {
                throw std::runtime_error("Cannot write the temporary state file");
            }
        }

        // bit of a workaround, since the state files do not have full disk paths
        SetCurrentDirectory(diskControl.getCurrentDiskFolder().c_str());
        Snapshot_SetFilename(filename.string());
        Snapshot_LoadState();
    }

} // namespace ra2
