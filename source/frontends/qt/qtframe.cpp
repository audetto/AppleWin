#include "StdAfx.h"
#include "qtframe.h"
#include "emulator.h"
#include "qdirectsound.h"

#include "Core.h"
#include "Utilities.h"

#include "apple2roms_data.h"

#include <QMdiSubWindow>
#include <QFile>
#include <QMessageBox>
#include <QStandardPaths>

#include <stdexcept>

QtFrame::QtFrame(Emulator *emulator, QMdiSubWindow *window)
    : LinuxFrame(true)
    , myEmulator(emulator)
    , myWindow(window)
    , myForceRepaint(false)
{
}

void QtFrame::SetForceRepaint(const bool force)
{
    myForceRepaint = force;
}

void QtFrame::VideoPresentScreen()
{
    myEmulator->refreshScreen(myForceRepaint);
}

void QtFrame::FrameRefreshStatus(int drawflags)
{
    if (drawflags & DRAW_TITLE)
    {
        GetAppleWindowTitle();
        myWindow->setWindowTitle(QString::fromStdString(g_pAppTitle));
    }
}

void QtFrame::Initialize(bool resetVideoState)
{
    LinuxFrame::Initialize(resetVideoState);
    FrameRefreshStatus(DRAW_TITLE);
    myEmulator->loadVideoSettings();
    myEmulator->displayLogo();
}

void QtFrame::Destroy()
{
    LinuxFrame::Destroy();
    myEmulator->unloadVideoSettings();
}

void QtFrame::SetZoom(const int x)
{
    myEmulator->setZoom(myWindow, x);
}

void QtFrame::Set43Ratio()
{
    myEmulator->set43AspectRatio(myWindow);
}

bool QtFrame::saveScreen(const QString &filename) const
{
    return myEmulator->saveScreen(filename);
}

int QtFrame::FrameMessageBox(LPCSTR lpText, LPCSTR lpCaption, UINT uType)
{
    QMessageBox::StandardButtons buttons = QMessageBox::Ok;
    QMessageBox::Icon icon = QMessageBox::Information;

    // the low nibble is the button type, not a bit mask
    switch (uType & MB_TYPEMASK)
    {
    case MB_OKCANCEL:
        buttons = QMessageBox::Ok | QMessageBox::Cancel;
        break;
    case MB_YESNOCANCEL:
        buttons = QMessageBox::Yes | QMessageBox::No | QMessageBox::Cancel;
        break;
    case MB_YESNO:
        buttons = QMessageBox::Yes | QMessageBox::No;
        break;
    default:
        break;
    }

    // the icon is in the next nibble
    switch (uType & MB_ICONMASK)
    {
    case MB_ICONERROR:
        icon = QMessageBox::Critical;
        break;
    case MB_ICONWARNING:
        icon = QMessageBox::Warning;
        break;
    case MB_ICONQUESTION:
        icon = QMessageBox::Question;
        break;
    default:
        break;
    }

    QMessageBox box(icon, QString::fromUtf8(lpCaption), QString::fromUtf8(lpText), buttons);
    const QMessageBox::StandardButton result = static_cast<QMessageBox::StandardButton>(box.exec());

    switch (result)
    {
    case QMessageBox::Ok:
        return IDOK;
    case QMessageBox::Yes:
        return IDYES;
    case QMessageBox::No:
        return IDNO;
    case QMessageBox::Cancel:
        return IDCANCEL;
    default:
        return IDOK;
    }
}

std::pair<const unsigned char *, unsigned int> QtFrame::GetResourceData(WORD id) const
{
    const auto it = apple2roms::data.find(id);
    if (it == apple2roms::data.end())
    {
        throw std::runtime_error("Cannot locate resource: " + std::to_string(id));
    }
    return it->second;
}

std::string QtFrame::Video_GetScreenShotFolder() const
{
    const QString pictures = QStandardPaths::writableLocation(QStandardPaths::PicturesLocation);
    return pictures.toStdString() + "/";
}

std::shared_ptr<SoundBuffer> QtFrame::CreateSoundBuffer(
    uint32_t dwBufferSize, uint32_t nSampleRate, int nChannels, const char *pszVoiceName)
{
    const auto buffer = QDirectSound::iCreateDirectSoundBuffer(dwBufferSize, nSampleRate, nChannels, pszVoiceName);
    return buffer;
}

void SingleStep(bool /* bReinit */)
{
}
