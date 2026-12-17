#pragma once

#include "libretro.h"

#include <filesystem>
#include <string>

namespace ra2
{

    // a "scheme://" path, whatever transport reading it needs
    bool isFrontendPath(const std::string &path);

    // Content on paths only the frontend can open (smb://, saf://, file://) is
    // brought onto the local file system, so the emulator keeps opening local files
    // only. One instance per Game, which owns it for as long as the copies are used:
    // its destructor removes the temporary working copies, while the copies in the
    // save folder stay (they hold what has been written to them).
    class VfsCopier
    {
    public:
        // fallbackFolder is used for the temporary copies when the system has none
        // (Android has no temporary folder by default)
        VfsCopier(const std::filesystem::path &fallbackFolder);
        ~VfsCopier();

        VfsCopier(const VfsCopier &) = delete;
        VfsCopier &operator=(const VfsCopier &) = delete;

        // source's content into dest, created or replaced; source may be a plain
        // path, a file:// URL, or a frontend-scheme path read through the frontend's
        // VFS; a partial dest is removed again on failure
        bool copyToLocal(const std::string &source, const std::filesystem::path &dest) const;

        // path itself if local, else a read-only working copy in a temporary folder
        // ("" if it cannot be made)
        std::string localCopy(const std::string &path) const;

    private:
        // the folder to put the temporary copies in when the system has none
        const std::filesystem::path myFallbackFolder;

        // set by the constructor when the frontend provides one
        const retro_vfs_interface *myVfs = nullptr;

        // the temporary folder, once the first working copy is made
        mutable std::filesystem::path myCopyFolder;

        const std::filesystem::path &copyFolder() const;
    };

} // namespace ra2
