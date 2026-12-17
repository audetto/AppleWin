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

    // file:// is not a frontend scheme: it is kept so content can be fed through a path
    // only VfsCopier opens (testing without a VFS frontend); the local path behind it
    std::string localFileUrlPath(const std::string &source)
    {
        if (source.compare(0, 7, "file://") != 0)
        {
            return std::string();
        }
        return source.substr(7);
    }

    bool copyLocalFile(const std::string &source, const std::filesystem::path &dest)
    {
        std::error_code error;
        return std::filesystem::copy_file(source, dest, std::filesystem::copy_options::overwrite_existing, error);
    }

    bool copyVfsFile(const retro_vfs_interface *vfs, const std::string &source, const std::filesystem::path &dest)
    {
        if (!vfs)
        {
            return false;
        }

        retro_vfs_file_handle *h =
            vfs->open(source.c_str(), RETRO_VFS_FILE_ACCESS_READ, RETRO_VFS_FILE_ACCESS_HINT_NONE);
        if (!h)
        {
            return false;
        }

        bool ok = false;
        {
            std::ofstream out(dest, std::ios::binary | std::ios::trunc);
            std::vector<char> buffer(1 << 16);
            int64_t n = 0;
            while (out && (n = vfs->read(h, buffer.data(), buffer.size())) > 0)
            {
                out.write(buffer.data(), n);
            }
            out.close();
            ok = out && n == 0;
        }
        vfs->close(h);

        return ok;
    }

} // namespace

namespace ra2
{

    bool isFrontendPath(const std::string &path)
    {
        // scheme "://" (RFC 3986: a letter, then letters, digits, '+', '-', '.')
        if (path.empty() || !isalpha((unsigned char)path[0]))
        {
            return false;
        }
        size_t i = 1;
        while (i < path.size() &&
               (isalnum((unsigned char)path[i]) || path[i] == '+' || path[i] == '-' || path[i] == '.'))
        {
            ++i;
        }
        return path.compare(i, 3, "://") == 0;
    }

    VfsCopier::VfsCopier(const std::filesystem::path &fallbackFolder)
        : myFallbackFolder(fallbackFolder)
    {
        retro_vfs_interface_info info = {1, nullptr};
        if (ra2::environ_cb && ra2::environ_cb(RETRO_ENVIRONMENT_GET_VFS_INTERFACE, &info) && info.iface)
        {
            myVfs = info.iface;
        }
    }

    VfsCopier::~VfsCopier()
    {
        if (!myCopyFolder.empty())
        {
            std::error_code error;
            std::filesystem::remove_all(myCopyFolder, error);
        }
    }

    const std::filesystem::path &VfsCopier::copyFolder() const
    {
        if (!myCopyFolder.empty())
        {
            return myCopyFolder;
        }

        std::error_code error;
        std::filesystem::path folder = std::filesystem::temp_directory_path(error);
        if (!error)
        {
            folder /= "applewin-libretro";
            if (std::filesystem::create_directories(folder, error) || std::filesystem::is_directory(folder, error))
            {
                myCopyFolder = folder;
                return myCopyFolder;
            }
        }

        // no temporary folder (Android has none by default): the save folder's
        if (!myFallbackFolder.empty())
        {
            folder = myFallbackFolder / "applewin-libretro-tmp";
            if (std::filesystem::create_directories(folder, error) || std::filesystem::is_directory(folder, error))
            {
                myCopyFolder = folder;
            }
        }
        return myCopyFolder;
    }

    bool VfsCopier::copyToLocal(const std::string &source, const std::filesystem::path &dest) const
    {
        // transport: file:// (a local file behind a path only this class opens), the
        // frontend's VFS for its schemes, the file system for everything else
        const std::string fileUrlPath = localFileUrlPath(source);
        const bool ok = !fileUrlPath.empty()     ? copyLocalFile(fileUrlPath, dest)
                        : isFrontendPath(source) ? copyVfsFile(myVfs, source, dest)
                                                 : copyLocalFile(source, dest);

        if (!ok)
        {
            std::error_code error;
            std::filesystem::remove(dest, error);
            log_cb(RETRO_LOG_ERROR, "Cannot copy %s to %s\n", source.c_str(), dest.string().c_str());
            return false;
        }
        log_cb(RETRO_LOG_INFO, "Copied %s to %s\n", source.c_str(), dest.string().c_str());
        return true;
    }

    std::string VfsCopier::localCopy(const std::string &path) const
    {
        if (!isFrontendPath(path))
        {
            return path;
        }

        const std::filesystem::path &folder = copyFolder();
        if (folder.empty())
        {
            log_cb(RETRO_LOG_ERROR, "No folder for a working copy of %s\n", path.c_str());
            return std::string();
        }

        // keeps the name (and with it the extension the emulator tells the format by)
        const std::filesystem::path copy = folder / std::filesystem::path(path).filename();
        return copyToLocal(path, copy) ? copy.string() : std::string();
    }

} // namespace ra2
