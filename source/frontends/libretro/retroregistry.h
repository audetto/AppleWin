#pragma once

#include "frontends/libretro/input/rkeyboard.h"
#include "frontends/libretro/diskcontrol.h"

#include <memory>

class Registry;

namespace common2
{
    class PTreeRegistry;
}

namespace ra2
{

    class Game;

    std::shared_ptr<common2::PTreeRegistry> createRetroRegistry();
    void setupRetroVariables();
    void applyRetroVariables(Game &game);

    // the frontend's disc menu starts on drive 1 (a new content is loaded, not resumed on a drive)
    void resetDiskControlDrive();

    KeyboardType getKeyboardEmulationType();
    PlaylistStartDisk getPlaylistStartDisk();
    bool getFloppyMultiDrive();
    bool getFloppyWriteProtect();
    Drive_e getDiskControlDrive();
    double getMouseSpeed();
    bool is280Lines();

} // namespace ra2
