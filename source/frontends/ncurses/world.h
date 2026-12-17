#pragma once

#include <csignal>

namespace na2
{

    class NFrame;

    int GetKeyPressed(NFrame &frame);
    void SetCtrlCHandler(const bool headless);

    extern volatile sig_atomic_t g_stop;

} // namespace na2
