#pragma once

#include "frontends/common2/gnuframe.h"
#include "frontends/ncurses/ncurses_safe.h"

#include <memory>

namespace na2
{

    class ASCIIArt;
    class EvDevPaddle;
    struct NCurses;

    class NFrame : public common2::GNUFrame
    {
    public:
        NFrame(const common2::EmulatorOptions &options, const std::shared_ptr<EvDevPaddle> &paddle);

        WINDOW *GetWindow();

        void Initialize(bool resetVideoState) override;
        void Destroy() override;
        void VideoPresentScreen() override;
        int FrameMessageBox(LPCSTR lpText, LPCSTR lpCaption, UINT uType) override;
        void FrameRefreshStatus(int drawflags) override;

        std::shared_ptr<SoundBuffer> CreateSoundBuffer(
            uint32_t dwBufferSize, uint32_t nSampleRate, int nChannels, const char *pszVoiceName) override;

        void ProcessEvDev();

        void ChangeColumns(const int x);
        void ChangeRows(const int x);
        void ToggleFullscreen();

        void Init(int rows, int columns);
        void ReInit();

    private:
        const std::shared_ptr<EvDevPaddle> myPaddle;

        bool myFullscreen;

        int myExtraRows = 0;
        int myExtraCols = 0;

        // limits of the last presented screen, used by ChangeRows() and ChangeColumns()
        int myMaxRowFactor = 1;
        int myMaxColFactor = 1;
        bool myEvenColumns = false;

        int myRows = -1;
        int myColumns = -1;
        int myTextFlashCounter = 0;
        bool myTextFlashState = false;

        std::shared_ptr<WINDOW> myFrame;
        std::shared_ptr<WINDOW> myStatus;
        std::shared_ptr<ASCIIArt> myAsciiArt;
        std::shared_ptr<NCurses> myNCurses;

        LPBYTE myTextBank1 = nullptr; // Aux
        LPBYTE myTextBank0 = nullptr; // Main
        LPBYTE myHiresBank1 = nullptr;
        LPBYTE myHiresBank0 = nullptr;

        void VideoUpdateFlash();

        chtype MapCharacter(Video &video, BYTE ch);

        // scale of the current window: each Apple II text cell is rowF x colF characters
        void GetCellFactors(int &rowF, int &colF) const;

        void Update40ColCell(Video &video, int x, int y, int offset);
        void Update80ColCell(Video &video, int x, int y, int offset);
        void UpdateLoResCell(Video &, int x, int y, int offset);
        void UpdateDLoResCell(Video &, int x, int y, int offset);
        void UpdateHiResCell(Video &, int x, int y, int offset);
        void UpdateDHiResCell(Video &, int x, int y, int offset);

        void InitialiseNCurses();
        void ForceInit(int rows, int columns, bool fullScreen);
    };

} // namespace na2
