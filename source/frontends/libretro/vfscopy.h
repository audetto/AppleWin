#pragma once

#include "libretro.h"

#include <filesystem>
#include <string>

namespace ra2
{

    // a "scheme://" path, whatever transport reading it needs
    bool isFrontendPath(const std::string &path);

    // a copy's file name, made after the source's: distinct even for sources sharing
    // their name, and stable, so a copy is reused rather than remade
    std::string uniqueCopyName(const std::string &source);

    // std::filesystem sees a scheme:// path as a relative one, so paths that may still
    // be frontend paths are handled as strings; these split either form
    std::string parentOf(const std::string &path); // up to the last '/'
    std::string stemOf(const std::string &path);   // the file name without its extension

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
        // (empty if it cannot be made)
        std::filesystem::path localCopy(const std::string &path) const;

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
