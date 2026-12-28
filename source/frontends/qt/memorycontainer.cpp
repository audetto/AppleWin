#include "memorycontainer.h"
#include "ui_memorycontainer.h"

#include "StdAfx.h"
#include "Memory.h"
#include "Debugger/Debugger_Types.h"

#include "viewbuffer.h"

namespace
{
    struct Metadata_t
    {
        qint64 begin;
        qint64 end;
        QColor fgcolor;
        QColor bgcolor;
        QString comment;
    };

    template <size_t N>
    void setupMemoryTab(QTabWidget *tabs, QWidget *tab, QHexView *view, quint8 *ptr, const Metadata_t (&metadata)[N])
    {
        if (!ptr)
        {
            tabs->removeTab(tabs->indexOf(tab));
            return;
        }

        char *base = reinterpret_cast<char *>(ptr);
        QHexDocument *document = QHexDocument::fromMemory<ViewBuffer>(base, _6502_MEM_LEN, tabs);
        view->setReadOnly(true);
        view->setDocument(document);

        for (const auto &entry : metadata)
        {
            view->setMetadata(entry.begin, entry.end, entry.fgcolor, entry.bgcolor, entry.comment);
        }
    }
} // namespace

MemoryContainer::MemoryContainer(QWidget *parent)
    : QTabWidget(parent)
    , ui(new Ui::MemoryContainer)
{
    ui->setupUi(this);

    const Metadata_t mainMetadata[] = {
        {0x0400, 0x0800, Qt::blue, Qt::yellow, "Text Video Page 1"},
        {0x0800, 0x0C00, Qt::black, Qt::yellow, "Text Video Page 2"},
        {0x2000, 0x4000, Qt::blue, Qt::yellow, "HiRes Video Page 1"},
        {0x4000, 0x6000, Qt::black, Qt::yellow, "HiRes Video Page 2"},
        {0xC000, 0xC100, Qt::white, Qt::blue, "Soft Switches"},
        {0xC100, 0xC800, Qt::white, Qt::red, "Peripheral Card Memory"},
        {0xF800, 0x10000, Qt::white, Qt::red, "System Monitor"},
    };
    setupMemoryTab(this, ui->tabMain, ui->main, MemGetMainPtr(0), mainMetadata);

    const Metadata_t auxMetadata[] = {
        {0x0400, 0x0800, Qt::blue, Qt::yellow, "Text Video Page 1"},
        {0x0800, 0x0C00, Qt::black, Qt::yellow, "Text Video Page 2"},
        {0x2000, 0x4000, Qt::blue, Qt::yellow, "HiRes Video Page 1"},
        {0x4000, 0x6000, Qt::black, Qt::yellow, "HiRes Video Page 2"},
    };
    setupMemoryTab(this, ui->tabAux, ui->aux, MemGetAuxPtr(0), auxMetadata);
}

MemoryContainer::~MemoryContainer()
{
    delete ui;
}
