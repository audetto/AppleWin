#pragma once

#include "frontends/sdl/sdlcompat.h"
#include <memory>
#include <iosfwd>
#include <string>

namespace sa2
{

    void printVideoInfo(std::ostream &os);

    void printAudioInfo(std::ostream &os);

    void printRendererInfo(
        std::ostream &os, const std::shared_ptr<SDL_Renderer> &ren, const SDL_PixelFormat pixelFormat,
        const int selectedDriver);

    // uType: MB_OK or MB_YESNO, optionally with an icon (MB_ICONSTOP, MB_ICONWARNING).
    // Returns IDOK, IDYES or IDNO.
    int showMessageBox(
        const std::shared_ptr<SDL_Window> &win, const std::string &title, const std::string &text, unsigned int uType);

    std::string decorateSDLError(const std::string &prefix);

    size_t getCanonicalModifiers(const SDL_KeyboardEvent &key);

} // namespace sa2
