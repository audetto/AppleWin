#pragma once

#include "libretro.h"

#include <string>

namespace ra2
{

    // Paths only the frontend can open (smb://, saf://): the core copies such a file to a local
    // one through the frontend's VFS (RETRO_ENVIRONMENT_GET_VFS_INTERFACE) and uses the copy, so
    // the emulator keeps opening local files only.
    void initVfs(retro_environment_t cb);

    // a "scheme://" path, with the frontend's VFS available
    bool isFrontendPath(const std::string &path);

    // path's content into the local file copy (created or replaced)
    bool copyFromFrontend(const std::string &path, const std::string &copy);

    // path itself if local, else a read-only working copy in a temporary folder ("" if it
    // cannot be made); the copies go with removeLocalCopies()
    std::string localCopy(const std::string &path);
    void removeLocalCopies();

} // namespace ra2
