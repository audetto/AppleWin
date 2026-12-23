#include "StdAfx.h"
#include "frontends/sdl/utils.h"
#include <ostream>

#define INDENT '\t'

namespace
{

#if SDL_VERSION_ATLEAST(3, 0, 0)
    void processProperty(void *userdata, SDL_PropertiesID props, const char *name)
    {
        std::ostream &os = *reinterpret_cast<std::ostream *>(userdata);
        const char *value = SDL_GetStringProperty(props, name, nullptr);
        if (value)
        {

            os << INDENT << name << ": " << value << std::endl;
        }
    }
#endif

} // namespace

namespace sa2
{

    void printVideoInfo(std::ostream &os)
    {
        os << "SDL Video driver (SDL_VIDEODRIVER): " << SDL_GetCurrentVideoDriver() << std::endl;
        for (int i = 0; i < SDL_GetNumVideoDrivers(); ++i)
        {
            os << INDENT << SDL_GetVideoDriver(i) << std::endl;
        }
    }

    void printAudioInfo(std::ostream &os)
    {
        os << "SDL Audio driver (SDL_AUDIODRIVER): " << SDL_GetCurrentAudioDriver() << std::endl;
        for (int i = 0; i < SDL_GetNumAudioDrivers(); ++i)
        {
            os << INDENT << SDL_GetAudioDriver(i) << std::endl;
        }

        os << "SDL Audio device: ";

        const int iscapture = 0;

#if SDL_VERSION_ATLEAST(3, 0, 0)
        // the default device name is not available in SDL3
#elif SDL_VERSION_ATLEAST(2, 24, 0)
        char *defaultDevice = nullptr;
        SDL_AudioSpec spec;
        if (!SDL_GetDefaultAudioInfo(&defaultDevice, &spec, iscapture))
        {
            os << defaultDevice;
            SDL_free(defaultDevice);
        }
        else
#endif

        {
            os << "<default>";
        }
        os << std::endl;

#if !SDL_VERSION_ATLEAST(3, 0, 0)
        for (int i = 0; i < SDL_GetNumAudioDevices(iscapture); ++i)
        {
            os << INDENT << SDL_GetAudioDeviceName(i, iscapture) << std::endl;
        }
#else
        int count = 0;
        SDL_AudioDeviceID *devices = SDL_GetAudioPlaybackDevices(&count);
        for (int i = 0; devices && i < count; ++i)
        {
            os << INDENT << SDL_GetAudioDeviceName(devices[i]) << std::endl;
        }
        SDL_free(devices);
#endif
    }

    void printRendererInfo(
        std::ostream &os, const std::shared_ptr<SDL_Renderer> &ren, const PixelFormat_t pixelFormat,
        const int selectedDriver)
    {
        const size_t n = SDL_GetNumRenderDrivers();
        os << "SDL Render drivers:" << std::endl;
        for (size_t i = 0; i < n; ++i)
        {
#if SDL_VERSION_ATLEAST(3, 0, 0)
            os << INDENT << i << ": " << SDL_GetRenderDriver(i) << std::endl;
#else
            SDL_RendererInfo info;
            SDL_GetRenderDriverInfo(i, &info);
            os << INDENT << i << ": " << info.name << std::endl;
#endif
        }

        os << "Active driver (" << selectedDriver << "): ";
#if SDL_VERSION_ATLEAST(3, 0, 0)
        os << SDL_GetRendererName(ren.get()) << std::endl;
        SDL_EnumerateProperties(SDL_GetRendererProperties(ren.get()), processProperty, &os);
#else
        SDL_RendererInfo info;
        if (SDL_GetRendererInfo(ren.get(), &info) == 0)
        {
            os << info.name << std::endl;
            os << INDENT << "SDL_RENDERER_PRESENTVSYNC: " << ((info.flags & SDL_RENDERER_PRESENTVSYNC) > 0)
               << std::endl;
            os << INDENT << "SDL_RENDERER_SOFTWARE: " << ((info.flags & SDL_RENDERER_SOFTWARE) > 0) << std::endl;
            os << INDENT << "SDL_RENDERER_ACCELERATED: " << ((info.flags & SDL_RENDERER_ACCELERATED) > 0) << std::endl;
            os << INDENT << "SDL_RENDERER_TARGETTEXTURE: " << ((info.flags & SDL_RENDERER_TARGETTEXTURE) > 0)
               << std::endl;
            os << "Pixel format: " << SDL_GetPixelFormatName(pixelFormat) << std::endl;
            for (size_t i = 0; i < info.num_texture_formats; ++i)
            {
                os << INDENT << SDL_GetPixelFormatName(info.texture_formats[i]) << std::endl;
            }
        }
        else
        {
            os << "#NA" << std::endl;
        }
#endif
    }

    int showMessageBox(
        const std::shared_ptr<SDL_Window> &win, const std::string &title, const std::string &text, unsigned int uType)
    {
        // button ids are the Windows ones, so they are returned as they are
        const SDL_MessageBoxButtonData yes = {SDL_MESSAGEBOX_BUTTON_RETURNKEY_DEFAULT, IDYES, "Yes"};
        const SDL_MessageBoxButtonData no = {SDL_MESSAGEBOX_BUTTON_ESCAPEKEY_DEFAULT, IDNO, "No"};
        const SDL_MessageBoxButtonData ok = {SDL_MESSAGEBOX_BUTTON_RETURNKEY_DEFAULT, IDOK, "OK"};

        const bool yesNo = (uType & MB_TYPEMASK) == MB_YESNO;
        const SDL_MessageBoxButtonData buttons[] = {yesNo ? yes : ok, no};
        const int numButtons = yesNo ? 2 : 1;

        const SDL_MessageBoxFlags icon = (uType & MB_ICONMASK) == MB_ICONHAND          ? SDL_MESSAGEBOX_ERROR
                                         : (uType & MB_ICONMASK) == MB_ICONEXCLAMATION ? SDL_MESSAGEBOX_WARNING
                                                                                       : SDL_MESSAGEBOX_INFORMATION;

        const SDL_MessageBoxData data = {icon, win.get(), title.c_str(), text.c_str(), numButtons, buttons, nullptr};

        int buttonid = -1;
        SDL_ShowMessageBox(&data, &buttonid);
        // buttonid is negative if the dialog is closed or fails
        return buttonid > 0 ? buttonid : (yesNo ? IDNO : IDOK);
    }

    std::string decorateSDLError(const std::string &prefix)
    {
        return prefix + ": " + SDL_GetError();
    }

    size_t getCanonicalModifiers(const SDL_KeyboardEvent &key)
    {
        // simplification of the handling of left and right version of the modifiers
        // so we can use equality == comparisons
        size_t modifiers = KMOD_NONE;
        if (SA2_KEY_MOD(key) & KMOD_CTRL)
        {
            modifiers |= KMOD_CTRL;
        }
        if (SA2_KEY_MOD(key) & KMOD_SHIFT)
        {
            modifiers |= KMOD_SHIFT;
        }
        if (SA2_KEY_MOD(key) & KMOD_ALT)
        {
            modifiers |= KMOD_ALT;
        }
        return modifiers;
    }

} // namespace sa2
