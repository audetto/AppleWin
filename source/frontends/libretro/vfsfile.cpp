#ifndef _GNU_SOURCE
#define _GNU_SOURCE // fopencookie
#endif
#include "frontends/libretro/vfsfile.h"

#include <cctype>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <unistd.h>

#if defined(__GLIBC__) || defined(__NEWLIB__)
#define RA2_VFS_FOPENCOOKIE 1
#elif defined(__ANDROID__) || defined(__APPLE__) || defined(__FreeBSD__) || defined(__NetBSD__) ||                  \
    defined(__OpenBSD__)
#define RA2_VFS_FUNOPEN 1
#endif

namespace
{

    const retro_vfs_interface *ourVfs = nullptr;
    unsigned ourVfsVersion = 0;

    // scheme "://" (RFC 3986: a letter, then letters, digits, '+', '-', '.')
    bool needsVfs(const char *filename)
    {
        if (!ourVfs || !filename)
        {
            return false;
        }
        const char *p = filename;
        if (!isalpha((unsigned char)*p))
        {
            return false;
        }
        while (isalnum((unsigned char)*p) || *p == '+' || *p == '-' || *p == '.')
        {
            ++p;
        }
        return p[0] == ':' && p[1] == '/' && p[2] == '/';
    }

#if defined(RA2_VFS_FOPENCOOKIE) || defined(RA2_VFS_FUNOPEN)

    retro_vfs_file_handle *handle(void *cookie)
    {
        return static_cast<retro_vfs_file_handle *>(cookie);
    }

    // RetroArch's seek returns 0 on success, not the new offset: the position
    // always comes from tell
    int64_t vfsSeek(void *cookie, int64_t offset, int whence)
    {
        const int mode = whence == SEEK_SET   ? RETRO_VFS_SEEK_POSITION_START
                         : whence == SEEK_CUR ? RETRO_VFS_SEEK_POSITION_CURRENT
                                              : RETRO_VFS_SEEK_POSITION_END;
        if (ourVfs->seek(handle(cookie), offset, mode) < 0)
        {
            return -1;
        }
        return ourVfs->tell(handle(cookie));
    }

    int vfsClose(void *cookie)
    {
        return ourVfs->close(handle(cookie)) == 0 ? 0 : EOF;
    }

#endif

#if defined(RA2_VFS_FOPENCOOKIE)

    ssize_t cookieRead(void *cookie, char *buf, size_t size)
    {
        const int64_t n = ourVfs->read(handle(cookie), buf, size);
        return n < 0 ? -1 : (ssize_t)n;
    }

    ssize_t cookieWrite(void *cookie, const char *buf, size_t size)
    {
        const int64_t n = ourVfs->write(handle(cookie), buf, size);
        return n < 0 ? 0 : (ssize_t)n;
    }

    // the offset type differs between C libraries (glibc off64_t, newlib _off64_t or _off_t)
    template <typename Offset> int cookieSeek(void *cookie, Offset *offset, int whence)
    {
        const int64_t pos = vfsSeek(cookie, *offset, whence);
        if (pos < 0)
        {
            return -1;
        }
        *offset = pos;
        return 0;
    }

    FILE *wrap(retro_vfs_file_handle *h, const char *mode)
    {
        cookie_io_functions_t io = {cookieRead, cookieWrite, cookieSeek, vfsClose};
        return fopencookie(h, mode, io);
    }

#elif defined(RA2_VFS_FUNOPEN)

    int funRead(void *cookie, char *buf, int size)
    {
        const int64_t n = ourVfs->read(handle(cookie), buf, size);
        return n < 0 ? -1 : (int)n;
    }

    int funWrite(void *cookie, const char *buf, int size)
    {
        const int64_t n = ourVfs->write(handle(cookie), buf, size);
        return n < 0 ? -1 : (int)n;
    }

    fpos_t funSeek(void *cookie, fpos_t offset, int whence)
    {
        return (fpos_t)vfsSeek(cookie, (int64_t)offset, whence);
    }

    FILE *wrap(retro_vfs_file_handle *h, const char *mode)
    {
        return funopen(h, funRead, funWrite, funSeek, vfsClose);
    }

#endif

} // namespace

namespace ra2
{

    void initVfs(retro_environment_t cb)
    {
        retro_vfs_interface_info info = {3, nullptr};
        if (cb(RETRO_ENVIRONMENT_GET_VFS_INTERFACE, &info) && info.iface)
        {
            ourVfs = info.iface;
            ourVfsVersion = info.required_interface_version;
        }
        else
        {
            info = {1, nullptr};
            if (cb(RETRO_ENVIRONMENT_GET_VFS_INTERFACE, &info) && info.iface)
            {
                ourVfs = info.iface;
                ourVfsVersion = info.required_interface_version;
            }
        }
    }

    FILE *vfsFopen(const char *filename, const char *mode)
    {
#if defined(RA2_VFS_FOPENCOOKIE) || defined(RA2_VFS_FUNOPEN)
        if (needsVfs(filename))
        {
            unsigned access = RETRO_VFS_FILE_ACCESS_READ;
            if (mode[0] == 'w')
            {
                access = strchr(mode, '+') ? RETRO_VFS_FILE_ACCESS_READ_WRITE : RETRO_VFS_FILE_ACCESS_WRITE;
            }
            else if (strchr(mode, '+'))
            {
                access = RETRO_VFS_FILE_ACCESS_READ_WRITE | RETRO_VFS_FILE_ACCESS_UPDATE_EXISTING;
            }
            retro_vfs_file_handle *h = ourVfs->open(filename, access, RETRO_VFS_FILE_ACCESS_HINT_NONE);
            if (!h)
            {
                return nullptr;
            }
            FILE *f = wrap(h, mode);
            if (!f)
            {
                ourVfs->close(h);
            }
            return f;
        }
#endif
        return fopen(filename, mode);
    }

    int vfsAccess(const char *filename, int mode)
    {
        if (needsVfs(filename))
        {
            // stat (VFS v3) tells whether it is there; writable or not, only
            // opening it for writing can tell, which CreateFile tries first
            if (ourVfsVersion >= 3)
            {
                int32_t size = 0;
                return (ourVfs->stat(filename, &size) & RETRO_VFS_STAT_IS_VALID) ? 0 : -1;
            }
            retro_vfs_file_handle *h =
                ourVfs->open(filename, RETRO_VFS_FILE_ACCESS_READ, RETRO_VFS_FILE_ACCESS_HINT_NONE);
            if (!h)
            {
                return -1;
            }
            ourVfs->close(h);
            return 0;
        }
        return access(filename, mode);
    }

    bool vfsReadFile(const std::string &filename, std::string &data)
    {
        FILE *f = vfsFopen(filename.c_str(), "rb");
        if (!f)
        {
            return false;
        }
        data.clear();
        char buffer[4096];
        size_t n;
        while ((n = fread(buffer, 1, sizeof(buffer), f)) > 0)
        {
            data.append(buffer, n);
        }
        fclose(f);
        return true;
    }

} // namespace ra2
