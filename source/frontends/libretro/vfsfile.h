#pragma once

#include "libretro.h"

#include <cstdio>
#include <string>

namespace ra2
{

    // The frontend's VFS (RETRO_ENVIRONMENT_GET_VFS_INTERFACE) for paths the C
    // library cannot open (smb://, saf://): files on them are opened as a FILE*
    // that reads and writes through the VFS, and the emulator's CreateFile and
    // GetFileAttributes use them. Local paths stay on stdio.
    void initVfs(retro_environment_t cb);

    FILE *vfsFopen(const char *filename, const char *mode);
    int vfsAccess(const char *filename, int mode);

    // the whole file, through the VFS when the path needs it; false if unreadable
    bool vfsReadFile(const std::string &filename, std::string &data);

} // namespace ra2
