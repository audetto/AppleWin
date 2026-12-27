#include "StdAfx.h"
#include "frontends/sdl/utils.h"
#include <ostream>

#define INDENT '\t'

namespace
{

    void processProperty(void *userdata, SDL_PropertiesID props, const char *name)
    {
        std::ostream &os = *reinterpret_cast<std::ostream *>(userdata);
        const char *value = SDL_GetStringProperty(props, name, nullptr);
        if (value)
        {

            os << INDENT << name << ": " << value << std::endl;
        }
    }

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

        os << "SDL Audio device: <default>" << std::endl;

        int count = 0;
        SDL_AudioDeviceID *devices = SDL_GetAudioPlaybackDevices(&count);
        for (int i = 0; devices && i < count; ++i)
        {
            os << INDENT << SDL_GetAudioDeviceName(devices[i]) << std::endl;
        }
        SDL_free(devices);
    }

    void printRendererInfo(
        std::ostream &os, const std::shared_ptr<SDL_Renderer> &ren, const SDL_PixelFormat pixelFormat,
        const int selectedDriver)
    {
        const size_t n = SDL_GetNumRenderDrivers();
        os << "SDL Render drivers:" << std::endl;
        for (size_t i = 0; i < n; ++i)
        {
            os << INDENT << i << ": " << SDL_GetRenderDriver(i) << std::endl;
        }

        os << "Active driver (" << selectedDriver << "): ";
        os << SDL_GetRendererName(ren.get()) << std::endl;
        SDL_EnumerateProperties(SDL_GetRendererProperties(ren.get()), processProperty, &os);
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
        size_t modifiers = SDL_KMOD_NONE;
        if (key.mod & SDL_KMOD_CTRL)
        {
            modifiers |= SDL_KMOD_CTRL;
        }
        if (key.mod & SDL_KMOD_SHIFT)
        {
            modifiers |= SDL_KMOD_SHIFT;
        }
        if (key.mod & SDL_KMOD_ALT)
        {
            modifiers |= SDL_KMOD_ALT;
        }
        return modifiers;
    }

} // namespace sa2
