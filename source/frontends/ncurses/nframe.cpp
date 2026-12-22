#include "StdAfx.h"
#include "frontends/common2/commonframe.h"
#include "frontends/common2/programoptions.h"
#include "frontends/ncurses/nframe.h"
#include "frontends/ncurses/colors.h"
#include "frontends/ncurses/asciiart.h"
#include "frontends/ncurses/evdevpaddle.h"
#include "Interface.h"
#include "Memory.h"
#include "Log.h"
#include "Core.h"
#include "CardManager.h"
#include "Disk.h"

#include <algorithm>
#include <locale.h>
#include <stdlib.h>

namespace
{

    // Fill a block of rows x cols with blanks and put ch in the middle.
    // The reverse attribute (inverse and flashing text) applies to the whole block.
    void DrawCharInBlock(WINDOW *win, int top, int left, int rows, int cols, chtype ch)
    {
        if (rows > 1 || cols > 1)
        {
            const chtype blank = ' ' | (ch & A_REVERSE);
            for (int i = 0; i < rows; ++i)
            {
                for (int j = 0; j < cols; ++j)
                {
                    mvwaddch(win, top + i, left + j, blank);
                }
            }
        }
        mvwaddch(win, top + rows / 2, left + cols / 2, ch);
    }

} // namespace

namespace na2
{

    struct NCurses
    {
        NCurses()
        {
            setlocale(LC_ALL, "");
            initscr();

            keypad(stdscr, true); // required for KEY_SLEFT
            curs_set(0);

            noecho();
            cbreak();
            timeout(0);
            set_escdelay(0);

            // make sure this happens when ncurses is indeed initialised
            colors = std::make_shared<GraphicsColors>(20, 20, 32);
        }
        ~NCurses()
        {
            endwin();
        }
        void allclear()
        {
            clear();
            refresh();
        }
        std::shared_ptr<GraphicsColors> colors;
    };

    NFrame::NFrame(const common2::EmulatorOptions &options, const std::shared_ptr<EvDevPaddle> &paddle)
        : common2::GNUFrame(options)
        , myPaddle(paddle)
        , myFullscreen(options.fullscreen)
    {
        // only initialise if actually used
        // so we can run headless
    }

    void NFrame::Initialize(bool resetVideoState)
    {
        CommonFrame::Initialize(resetVideoState);
        myTextFlashCounter = 0;
        myTextFlashState = false;
        myAsciiArt = std::make_shared<ASCIIArt>();
    }

    void NFrame::Destroy()
    {
        CommonFrame::Destroy();
        myTextFlashCounter = 0;
        myTextFlashState = false;
        myFrame.reset();
        myStatus.reset();
        myAsciiArt.reset();
        myRows = -1;
        myColumns = -1;

        myNCurses.reset();
    }

    void NFrame::ProcessEvDev()
    {
        myPaddle->poll();
    }

    void NFrame::ChangeColumns(const int x)
    {
        int rows, columns;
        myAsciiArt->getRequestedSize(rows, columns);

        // with 80 column text only even factors are possible
        const int step = myEvenColumns ? 2 : 1;
        const int lowest = step;
        int highest = myMaxColFactor;
        if (myEvenColumns)
        {
            highest = std::max(2, highest & ~1);
        }

        // start from what is on screen, then move by one visible step
        columns = std::max(lowest, std::min(highest, columns));
        if (myEvenColumns)
        {
            columns &= ~1;
        }
        columns = std::max(lowest, std::min(highest, columns + x * step));

        myAsciiArt->setRequestedSize(rows, columns);
    }

    void NFrame::ChangeRows(const int x)
    {
        int rows, columns;
        myAsciiArt->getRequestedSize(rows, columns);

        // start from what is on screen, then move by one visible step
        rows = std::max(1, std::min(myMaxRowFactor, rows));
        rows = std::max(1, std::min(myMaxRowFactor, rows + x));

        myAsciiArt->setRequestedSize(rows, columns);
    }

    void NFrame::ToggleFullscreen()
    {
        myFullscreen = !myFullscreen;
    }

    void NFrame::ReInit()
    {
        ForceInit(myRows, myColumns);
    }

    void NFrame::ForceInit(int rows, int columns)
    {
        InitialiseNCurses();
        const bool hadFrame = static_cast<bool>(myFrame);

        myRows = rows;
        myColumns = columns;

        constexpr int statusHeight = 8;
        const int frameHeight = 1 + myRows + 1;
        const int width = 1 + myColumns + 1;
        const int left = std::max(0, (COLS - width) / 2);

        myFrame.reset(newwin(frameHeight, width, 0, left), delwin);
        if (hadFrame || myFrame)
        {
            myNCurses->allclear();
        }

        if (!myFrame)
        {
            // terminal too small; skip drawing until the next resize
            myStatus.reset();
            return;
        }

        box(myFrame.get(), 0, 0);
        wtimeout(myFrame.get(), 0);
        keypad(myFrame.get(), true);
        wrefresh(myFrame.get());

        // Show the status window whenever it fits below the frame (including fullscreen).
        if (frameHeight + statusHeight <= LINES)
        {
            myStatus.reset(newwin(statusHeight, width, frameHeight, left), delwin);
            FrameRefreshStatus(DRAW_LEDS | DRAW_BUTTON_DRIVES | DRAW_DISK_STATUS);
        }
        else
        {
            myStatus.reset();
        }
    }

    void NFrame::Init(int rows, int columns)
    {
        if (!myFrame || myRows != rows || myColumns != columns)
        {
            ForceInit(rows, columns);
        }
    }

    WINDOW *NFrame::GetWindow()
    {
        return myFrame.get();
    }

    void NFrame::InitialiseNCurses()
    {
        if (!myNCurses)
        {
            myNCurses = std::make_shared<NCurses>();
        }
    }

    void NFrame::VideoPresentScreen()
    {
        VideoUpdateFlash();

        Video &video = GetVideo();

        // see NTSC_SetVideoMode in NTSC.cpp
        // we shoudl really use g_nTextPage and g_nHiresPage
        const int displaypage2 = (video.VideoGetSWPAGE2() && !video.VideoGetSW80STORE()) ? 1 : 0;

        myHiresBank1 = MemGetAuxPtr(0x2000 << displaypage2);
        myHiresBank0 = MemGetMainPtr(0x2000 << displaypage2);
        myTextBank1 = MemGetAuxPtr(0x400 << displaypage2);
        myTextBank0 = MemGetMainPtr(0x400 << displaypage2);

        typedef void (NFrame::*VideoUpdateFuncPtr_t)(Video &, int, int, int);

        VideoUpdateFuncPtr_t update;

        int rowFactor, colFactor;
        myAsciiArt->getRequestedSize(rowFactor, colFactor);

        constexpr int frameBorder = 2; // top+bottom or left+right
        const int maxRowFactor = std::max(1, (LINES - frameBorder) / 24);
        const int maxColFactor = std::max(1, (COLS - frameBorder) / 40);
        myMaxRowFactor = maxRowFactor;
        myMaxColFactor = maxColFactor;
        // 80 column text (also in mixed mode): each character gets half of a cell,
        // so the column factor must be even. Double lo-res will need the same rule
        // (it is fixed at 1x2 below until it is implemented).
        myEvenColumns =
            video.VideoGetSW80COL() && (video.VideoGetSWTEXT() || video.VideoGetSWMIXED() || video.VideoGetSWDHIRES());

        if (!video.VideoGetSWTEXT() && video.VideoGetSWDHIRES() && video.VideoGetSW80COL())
        {
            // double hi-res and double lo-res: not supported
            rowFactor = 1;
            colFactor = 2;
            if (video.VideoGetSWHIRES())
            {
                update = &NFrame::UpdateDHiResCell;
            }
            else
            {
                update = &NFrame::UpdateDLoResCell;
            }
        }
        else
        {
            if (myFullscreen)
            {
                rowFactor = maxRowFactor;
                colFactor = maxColFactor;
            }
            else
            {
                rowFactor = std::min(maxRowFactor, rowFactor);
                colFactor = std::min(maxColFactor, colFactor);
            }

            if (video.VideoGetSWTEXT())
            {
                update = video.VideoGetSW80COL() ? &NFrame::Update80ColCell : &NFrame::Update40ColCell;
            }
            else if (video.VideoGetSWHIRES())
            {
                update = &NFrame::UpdateHiResCell;
            }
            else
            {
                update = &NFrame::UpdateLoResCell;
            }
        }

        if (myEvenColumns)
        {
            colFactor = std::max(2, colFactor & ~1);
        }

        Init(24 * rowFactor, 40 * colFactor);
        myAsciiArt->init(rowFactor, colFactor);

        if (!myFrame)
        {
            return;
        }

        if (g_nAppMode != MODE_RUNNING)
        {
            wattron(myFrame.get(), A_DIM);
        }

        int y = 0;
        while (y < 20)
        {
            int offset = ((y & 7) << 7) + ((y >> 3) * 40);
            int x = 0;
            while (x < 40)
            {
                (this->*update)(video, x, y, offset + x);
                ++x;
            }
            ++y;
        }

        if (video.VideoGetSWMIXED())
        {
            update = video.VideoGetSW80COL() ? &NFrame::Update80ColCell : &NFrame::Update40ColCell;
        }

        while (y < 24)
        {
            int offset = ((y & 7) << 7) + ((y >> 3) * 40);
            int x = 0;
            while (x < 40)
            {
                (this->*update)(video, x, y, offset + x);
                ++x;
            }
            ++y;
        }

        if (g_nAppMode != MODE_RUNNING)
        {
            wattroff(myFrame.get(), A_DIM);
        }

        wrefresh(myFrame.get());
    }

    void NFrame::FrameRefreshStatus(int /* drawflags */)
    {
        if (myStatus)
        {
            werase(myStatus.get());
            box(myStatus.get(), 0, 0);

            int row = 0;

            CardManager &cardManager = GetCardMgr();
            if (cardManager.QuerySlot(SLOT6) == CT_Disk2)
            {
                Disk2InterfaceCard &disk2 = dynamic_cast<Disk2InterfaceCard &>(cardManager.GetRef(SLOT6));
                const size_t maximumWidth = myColumns - 6; // 6 is the width of "S6D1: "
                for (UINT i = DRIVE_1; i <= DRIVE_2; ++i)
                {
                    const std::string name = disk2.GetBaseName(i).substr(0, maximumWidth);
                    mvwprintw(myStatus.get(), ++row, 1, "S6D%d: %s", 1 + i, name.c_str());
                }
            }
            else
            {
                row += DRIVE_2 - DRIVE_1 + 1;
            }

            ++row;

            mvwprintw(myStatus.get(), ++row, 1, "F2 Reset   F3 Pause   F4 Exit");
            mvwprintw(myStatus.get(), ++row, 1, "F5 Swap    F6 Screen  F7 CtrlReset");
            mvwprintw(myStatus.get(), ++row, 1, "F11 Save   F12 Load");
            wrefresh(myStatus.get());
        }
    }

    void NFrame::VideoUpdateFlash()
    {
        ++myTextFlashCounter;

        if (myTextFlashCounter == 16) // Flash rate = 0.5 * 60 / 16 Hz (as we need 2 changes for a period)
        {
            myTextFlashCounter = 0;
            myTextFlashState = !myTextFlashState;
        }
    }

    chtype NFrame::MapCharacter(Video &video, BYTE ch)
    {
        const char low = ch & 0x7f;
        const char high = ch & 0x80;

        chtype result = low;

        const int code = low >> 5;
        switch (code)
        {
        case 0:             // 00 - 1F
            result += 0x40; // UPPERCASE
            break;
        case 1: // 20 - 3F
            // SPECIAL CHARACTER
            break;
        case 2: // 40 - 5F
            // UPPERCASE
            break;
        case 3: // 60 - 7F
            // LOWERCASE
            if (high == 0 && !video.VideoGetSWAltCharSet())
            {
                result -= 0x40;
            }
            break;
        }

        if (result == 0x7f)
        {
            result = ACS_CKBOARD;
        }

        if (!high)
        {
            if (!video.VideoGetSWAltCharSet() && (low >= 0x40))
            {
                // result |= A_BLINK; // does not work on my terminal
                if (myTextFlashState)
                {
                    result |= A_REVERSE;
                }
            }
            else
            {
                result |= A_REVERSE;
            }
        }

        return result;
    }

    void NFrame::GetCellFactors(int &rowF, int &colF) const
    {
        // the window is (24 * rowF) x (40 * colF)
        rowF = std::max(1, myRows / 24);
        colF = std::max(1, myColumns / 40);
    }

    void NFrame::Update40ColCell(Video &video, int x, int y, int offset)
    {
        BYTE ch = *(myTextBank0 + offset);

        int rowF, colF;
        GetCellFactors(rowF, colF);

        const chtype ch2 = MapCharacter(video, ch);
        DrawCharInBlock(myFrame.get(), 1 + rowF * y, 1 + colF * x, rowF, colF, ch2);
    }

    void NFrame::Update80ColCell(Video &video, int x, int y, int offset)
    {
        BYTE ch1 = *(myTextBank1 + offset);
        BYTE ch2 = *(myTextBank0 + offset);

        WINDOW *win = myFrame.get();

        // each cell holds two characters, each in a block of half the cell width
        int rowF, colF;
        GetCellFactors(rowF, colF);
        const int w = std::max(1, colF / 2);
        const int top = 1 + rowF * y;
        const int left = 1 + colF * x;

        const chtype ch12 = MapCharacter(video, ch1);
        DrawCharInBlock(win, top, left, rowF, w, ch12);

        const chtype ch22 = MapCharacter(video, ch2);
        DrawCharInBlock(win, top, left + w, rowF, w, ch22);
    }

    void NFrame::UpdateLoResCell(Video &, int x, int y, int offset)
    {
        BYTE val = *(myTextBank0 + offset);

        const int pair = myNCurses->colors->getPair(val);

        WINDOW *win = myFrame.get();

        wcolor_set(win, pair, NULL);
        // a cell holds two pixels: foreground on top, background below.
        // The top rowF / 2 rows are solid foreground, the bottom rowF / 2 rows solid background,
        // and with an odd rowF the middle row is split in half.
        int rowF, colF;
        GetCellFactors(rowF, colF);
        for (int i = 0; i < rowF; ++i)
        {
            const char *block;
            if (2 * i + 1 < rowF)
            {
                block = "\u2588"; // full block: foreground
            }
            else if (2 * i + 1 == rowF)
            {
                block = "\u2580"; // upper half: foreground over background
            }
            else
            {
                block = " "; // background
            }
            for (int j = 0; j < colF; ++j)
            {
                mvwaddstr(win, 1 + rowF * y + i, 1 + colF * x + j, block);
            }
        }
        wcolor_set(win, 0, NULL);
    }

    void NFrame::UpdateDLoResCell(Video &, int x, int y, int offset)
    {
    }

    void NFrame::UpdateHiResCell(Video &, int x, int y, int offset)
    {
        const BYTE *base = myHiresBank0 + offset;

        const ASCIIArt::array_char_t &chs = myAsciiArt->getCharacters(base);

        const int rows = chs.size();
        const int cols = chs.empty() ? 0 : chs[0].size();

        WINDOW *win = myFrame.get();

        const GraphicsColors &colors = *myNCurses->colors;

        for (size_t i = 0; i < rows; ++i)
        {
            for (size_t j = 0; j < cols; ++j)
            {
                const int pair = colors.getGrey(chs[i][j].foreground, chs[i][j].background);

                wcolor_set(win, pair, NULL);
                mvwaddstr(win, 1 + rows * y + i, 1 + cols * x + j, chs[i][j].c);
            }
        }
        wcolor_set(win, 0, NULL);
    }

    void NFrame::UpdateDHiResCell(Video &, int x, int y, int offset)
    {
    }

    int NFrame::FrameMessageBox(LPCSTR lpText, LPCSTR lpCaption, UINT uType)
    {
        LogFileOutput("MessageBox:\n%s\n%s\n\n", lpCaption, lpText);
        return IDOK;
    }

    std::shared_ptr<SoundBuffer> NFrame::CreateSoundBuffer(
        uint32_t dwBufferSize, uint32_t nSampleRate, int nChannels, const char *pszVoiceName)
    {
        return nullptr;
    }

} // namespace na2
