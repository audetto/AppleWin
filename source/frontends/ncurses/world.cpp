#include "frontends/ncurses/world.h"
#include "StdAfx.h"

#include <signal.h>

#include "linux/keyboardbuffer.h"

#include "frontends/ncurses/nframe.h"

// #define KEY_LOGGING_VERBOSE

#ifdef KEY_LOGGING_VERBOSE
#include "Log.h"
#endif

namespace
{

    volatile sig_atomic_t g_ctrlC = 0;

    void sig_handler_pass(int signo)
    {
        // Ctrl-C: only set a flag here, the key is queued from GetKeyPressed()
        // because addKeyToBuffer() is not async-signal-safe.
        g_ctrlC = 1;
    }

    void sig_handler_exit(int signo)
    {
        na2::g_stop = 1;
    }

} // namespace

namespace na2
{

    volatile sig_atomic_t g_stop = 0;

    void SetCtrlCHandler(const bool headless)
    {
        if (headless)
        {
            signal(SIGINT, sig_handler_exit);
        }
        else
        {
            signal(SIGINT, sig_handler_pass);
            // pass Ctrl-C to the emulator
        }
    }

    int GetKeyPressed(NFrame &frame)
    {
        if (g_ctrlC)
        {
            g_ctrlC = 0;
            addKeyToBuffer(0x03);
        }

        WINDOW *window = frame.GetWindow();
        if (!window)
        {
            // Fall back to stdscr so KEY_RESIZE and F4 still work when myFrame is null.
            // In headless mode ncurses is not initialised, so stdscr is null.
            window = stdscr;
            if (!window)
            {
                return ERR;
            }
        }

        const int inch = wgetch(window);

#ifdef KEY_LOGGING_VERBOSE
        if (inch != ERR)
        {
            LogFileOutput("wgetch = %3d\n", inch);
        }
#endif

        int ch = ERR;

        /*
        Ctrl & Alt - Arrows are not quite right.
        I have changed them many times and I suspect they are terminal-dependent.
        */

        switch (inch)
        {
        case ERR:
            break;
        case '\n':
        case KEY_ENTER:
            ch = 0x0d; // ENTER
            break;
        case KEY_BACKSPACE:
        case KEY_LEFT:
            ch = 0x08;
            break;
        case KEY_RIGHT:
            ch = 0x15;
            break;
        case KEY_UP:
            ch = 0x0b;
            break;
        case KEY_DOWN:
            ch = 0x0a;
            break;
        case KEY_DC: // DEL
            ch = 0x7f;
            break;
        case KEY_RESIZE:
            frame.ReInit();
            break;
        case KEY_SLEFT:
            frame.ChangeColumns(-1);
            break;
        case KEY_SRIGHT:
            frame.ChangeColumns(+1);
            break;
        case KEY_SR: // scroll-backward key = Shift UP
            frame.ChangeRows(-1);
            break;
        case KEY_SF: // scroll-forward key = Shift DOWN
            frame.ChangeRows(+1);
            break;
        default:
            if (inch < 0x80)
            {
                ch = inch;
                // Standard for Apple II is Upper case
                if (ch >= 'A' && ch <= 'Z')
                {
                    ch += 'a' - 'A';
                }
                else if (ch >= 'a' && ch <= 'z')
                {
                    ch -= 'a' - 'A';
                }
            }
        }

        if (ch != ERR)
        {
            addKeyToBuffer(ch);
            return ERR;
        }
        else
        {
            // pass it back
            return inch;
        }
    }

} // namespace na2
