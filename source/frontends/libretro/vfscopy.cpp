#include "frontends/libretro/vfscopy.h"
#include "frontends/libretro/environment.h"

#include <cctype>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <system_error>
#include <vector>

namespace
{

    const retro_vfs_interface *ourVfs = nullptr;

    // where localCopy() puts its copies, once made
    std::filesystem::path ourCopyFolder;

    std::filesystem::path copyFolder()
    {
        if (!ourCopyFolder.empty())
        {
            return ourCopyFolder;
        }

        std::error_code error;
        std::filesystem::path folder = std::filesystem::temp_directory_path(error);
        if (!error)
        {
            folder /= "applewin-libretro";
            if (std::filesystem::create_directories(folder, error) || std::filesystem::is_directory(folder, error))
            {
                ourCopyFolder = folder;
                return ourCopyFolder;
            }
        }

        // no temporary folder (Android has none by default): the save folder's
        if (!ra2::save_directory.empty())
        {
            folder = std::filesystem::path(ra2::save_directory) / "applewin-libretro-tmp";
            if (std::filesystem::create_directories(folder, error) || std::filesystem::is_directory(folder, error))
            {
                ourCopyFolder = folder;
            }
        }
        return ourCopyFolder;
    }

} // namespace

namespace ra2
{

    void initVfs(retro_environment_t cb)
    {
        retro_vfs_interface_info info = {1, nullptr};
        if (cb(RETRO_ENVIRONMENT_GET_VFS_INTERFACE, &info) && info.iface)
        {
            ourVfs = info.iface;
        }
    }

    bool isFrontendPath(const std::string &path)
    {
        // scheme "://" (RFC 3986: a letter, then letters, digits, '+', '-', '.')
        if (!ourVfs || path.empty() || !isalpha((unsigned char)path[0]))
        {
            return false;
        }
        size_t i = 1;
        while (i < path.size() && (isalnum((unsigned char)path[i]) || path[i] == '+' || path[i] == '-' || path[i] == '.'))
        {
            ++i;
        }
        return path.compare(i, 3, "://") == 0;
    }

    bool copyFromFrontend(const std::string &path, const std::string &copy)
    {
        retro_vfs_file_handle *h = ourVfs->open(path.c_str(), RETRO_VFS_FILE_ACCESS_READ, RETRO_VFS_FILE_ACCESS_HINT_NONE);
        if (!h)
        {
            log_cb(RETRO_LOG_ERROR, "Cannot open %s\n", path.c_str());
            return false;
        }

        bool ok = false;
        {
            std::ofstream out(copy, std::ios::binary | std::ios::trunc);
            std::vector<char> buffer(1 << 16);
            int64_t n = 0;
            while (out && (n = ourVfs->read(h, buffer.data(), buffer.size())) > 0)
            {
                out.write(buffer.data(), n);
            }
            ok = out && n == 0;
        }
        ourVfs->close(h);

        if (!ok)
        {
            log_cb(RETRO_LOG_ERROR, "Cannot copy %s to %s\n", path.c_str(), copy.c_str());
            std::error_code error;
            std::filesystem::remove(copy, error);
            return false;
        }
        log_cb(RETRO_LOG_INFO, "Copied %s to %s\n", path.c_str(), copy.c_str());
        return true;
    }

    std::string localCopy(const std::string &path)
    {
        if (!isFrontendPath(path))
        {
            return path;
        }

        const std::filesystem::path folder = copyFolder();
        if (folder.empty())
        {
            return std::string();
        }

        // keeps the name (and with it the extension the emulator tells the format by)
        const std::string copy = (folder / std::filesystem::path(path).filename()).string();
        return copyFromFrontend(path, copy) ? copy : std::string();
    }

    void removeLocalCopies()
    {
        if (!ourCopyFolder.empty())
        {
            std::error_code error;
            std::filesystem::remove_all(ourCopyFolder, error);
            ourCopyFolder.clear();
        }
    }

} // namespace ra2
