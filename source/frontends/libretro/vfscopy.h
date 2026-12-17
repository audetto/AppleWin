#pragma once

#include "libretro.h"

#include <filesystem>
#include <string>

namespace ra2
{

    // Paths only the frontend can open (smb://, saf://, file://): the core reads such a file
    // into a local one through copyToLocal(), so the emulator keeps opening local files only.
    void initVfs(retro_environment_t cb);

    // a "scheme://" path, whatever transport reading it needs
    bool isFrontendPath(const std::string &path);

    // source's content into dest, created or replaced; source may be a plain path, a
    // file:// URL, or a frontend-scheme path read through the frontend's VFS; a partial
    // dest is removed again on failure
    bool copyToLocal(const std::string &source, const std::filesystem::path &dest);

    // path itself if local, else a read-only working copy in a temporary folder ("" if it
    // cannot be made); the copies go with removeLocalCopies()
    std::string localCopy(const std::string &path);
    void removeLocalCopies();

} // namespace ra2
