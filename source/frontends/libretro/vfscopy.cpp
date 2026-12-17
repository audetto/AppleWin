#include "frontends/libretro/vfscopy.h"
#include "frontends/libretro/environment.h"

#include <cctype>
#include <cstdint>
#include <cstdio>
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

    std::string fileNameOf(const std::string &path)
    {
        const size_t pos = path.find_last_of('/');
        return (pos == std::string::npos) ? path : path.substr(pos + 1);
    }

    // a file name split into its stem and its extension, '.' included
    void splitFileName(const std::string &name, std::string &stem, std::string &extension)
    {
        const size_t pos = name.find_last_of('.');
        if (pos == std::string::npos || pos == 0)
        {
            stem = name;
            extension.clear();
        }
        else
        {
            stem = name.substr(0, pos);
            extension = name.substr(pos);
        }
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

    std::string uniqueCopyName(const std::string &source)
    {
        // FNV-1a of the whole source path: different folders holding the same file name
        // must not end up on the same copy
        uint64_t hash = 1469598103934665603ull;
        for (const char c : source)
        {
            hash ^= static_cast<unsigned char>(c);
            hash *= 1099511628211ull;
        }
        char hashString[9];
        snprintf(hashString, sizeof(hashString), "%08llx", static_cast<unsigned long long>(hash >> 32));

        // string decomposition: a scheme:// source is not a std::filesystem path
        std::string stem;
        std::string extension;
        splitFileName(fileNameOf(source), stem, extension);
        return stem + "-" + hashString + extension;
    }

    std::string parentOf(const std::string &path)
    {
        const size_t pos = path.find_last_of('/');
        return (pos == std::string::npos) ? std::string() : path.substr(0, pos);
    }

    std::string stemOf(const std::string &path)
    {
        std::string stem;
        std::string extension;
        splitFileName(fileNameOf(path), stem, extension);
        return stem;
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

    std::filesystem::path VfsCopier::localCopy(const std::string &path) const
    {
        if (!isFrontendPath(path))
        {
            return std::filesystem::path(path);
        }

        const std::filesystem::path &folder = copyFolder();
        if (folder.empty())
        {
            log_cb(RETRO_LOG_ERROR, "No folder for a working copy of %s\n", path.c_str());
            return std::filesystem::path();
        }

        // keeps stem and extension (the emulator tells the format by the latter); the
        // source's hash keeps different sources' copies apart
        const std::filesystem::path copy = folder / uniqueCopyName(path);
        return copyToLocal(path, copy) ? copy : std::filesystem::path();
    }

} // namespace ra2
