/* Copyright (c) 2013-2017 Stanislaw Halik
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 */

#include "init.hpp"
#include "migration/migration.hpp"
#include "options/options.hpp"
using namespace options;
#include "compat/library-path.hpp"
#include "compat/arch.hpp"

#include <memory>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cstdio>

#include <QApplication>
#include <QStyleFactory>
#include <QLocale>
#include <QTranslator>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QString>
#include <QOperatingSystemVersion>
#include <QMutex>
#include <QLocalServer>
#include <QLocalSocket>

#include <QDebug>

#include <cfloat>
#include <cfenv>

#ifdef __MINGW32__
extern "C" __declspec(dllimport) unsigned __cdecl _controlfp(unsigned, unsigned);
#endif

using std::intptr_t;

static void set_fp_mask()
{
#if defined OTR_ARCH_DENORM_DAZ
    _MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON);
#elif defined OTR_ARCH_DENORM_FTZ
    _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);
#endif

#ifdef OTR_ARCH_FPU_MASK
    _MM_SET_EXCEPTION_MASK(_MM_MASK_MASK);
#endif

#ifdef __APPLE__
#if defined __i386__ || defined __x86_64__
    fesetenv(FE_DFL_DISABLE_SSE_DENORMS_ENV);
#endif
#endif

#ifdef _WIN32
#   ifdef __clang__
#       pragma clang diagnostic push
#       pragma clang diagnostic ignored "-Wreserved-id-macro"
#   endif
#   ifndef _DN_FLUSH
#       define _DN_FLUSH 0x01000000
#   endif
#   ifndef _MCW_DN
#       define _MCW_DN 0x03000000
#   endif
#   ifdef __clang__
#       pragma clang diagnostic pop
#   endif
    _controlfp(_DN_FLUSH, _MCW_DN);
#endif
}

#ifdef OTR_X11_THREADS
#include <X11/Xlib.h>
static void enable_x11_threads()
{
    (void)XInitThreads();
}
#endif

static void set_qt_style()
{
#if defined _WIN32 || defined __APPLE__
    // our layouts on OSX make some control wrongly sized -sh 20160908
    {
        const char* const preferred[] {
#ifdef __APPLE__
            "macintosh", "fusion", "windowsvista", "windows",
#else
            "fusion", "windowsvista", "windows", "windowsxp",
#endif
        };
        for (const char* style_name : preferred)
            if (QStyle* s = QStyleFactory::create(style_name); s != nullptr)
            {
                QApplication::setStyle(s);
                break;
            }
    }
#endif
}

#include <string>

#ifdef _WIN32
#   include <windows.h>
#   include <malloc.h>
#else
#   include <alloca.h>
#endif

static void qdebug_to_console(QtMsgType loglevel, const QMessageLogContext& ctx, const QString &msg)
{
    const char* level;

    switch (loglevel)
    {
    default:
    case QtDebugMsg: level = "DEBUG"; break;
    case QtWarningMsg: level = "WARN"; break;
    case QtCriticalMsg: level = "CRIT"; break;
    case QtFatalMsg: level = "FATAL"; break;
    case QtInfoMsg: level = "INFO"; break;
    }

#ifdef _WIN32
    static_assert(sizeof(wchar_t) == sizeof(decltype(*msg.utf16())));

    if (IsDebuggerPresent())
    {
        static QMutex lock;
        QMutexLocker l(&lock);

        const wchar_t* const bytes = (const wchar_t*)msg.utf16();

        OutputDebugStringW(bytes);
        OutputDebugStringW(L"\n");
    }
    else
#endif
    {
#if defined _WIN32
        const wchar_t* const bytes = (const wchar_t*)msg.utf16();
#else
        unsigned len = (unsigned)msg.size()+1;
        wchar_t* const bytes = (wchar_t*)alloca(len * sizeof(wchar_t));
        bytes[len-1] = 0;
        (void)msg.toWCharArray(bytes);
#endif
        if (ctx.file)
            std::fprintf(stderr, "%s [%s:%d]: %ls\n", level, ctx.file, ctx.line, bytes);
        else
            std::fprintf(stderr, "%s %ls\n", level, bytes);
        std::fflush(stderr);
    }
}

static void apply_modern_dark_theme()
{
    if (QStyle* fusion = QStyleFactory::create(QStringLiteral("Fusion")); fusion != nullptr)
        QApplication::setStyle(fusion);

    QPalette p;
    const QColor canvas(0x0F, 0x11, 0x17);
    const QColor panel(0x18, 0x1B, 0x24);
    const QColor base(0x12, 0x15, 0x1E);
    const QColor border(0x25, 0x2A, 0x37);
    const QColor accent(0x3B, 0x82, 0xF6);
    const QColor text(0xF1, 0xF5, 0xF9);
    const QColor muted(0x64, 0x74, 0x8B);

    p.setColor(QPalette::Window, canvas);
    p.setColor(QPalette::WindowText, text);
    p.setColor(QPalette::Base, base);
    p.setColor(QPalette::AlternateBase, panel);
    p.setColor(QPalette::ToolTipBase, panel);
    p.setColor(QPalette::ToolTipText, text);
    p.setColor(QPalette::Text, text);
    p.setColor(QPalette::PlaceholderText, muted);
    p.setColor(QPalette::Button, panel);
    p.setColor(QPalette::ButtonText, text);
    p.setColor(QPalette::BrightText, QColor(0x06, 0xB6, 0xD4));
    p.setColor(QPalette::Link, accent);
    p.setColor(QPalette::Highlight, accent);
    p.setColor(QPalette::HighlightedText, Qt::white);
    p.setColor(QPalette::Mid, border);
    p.setColor(QPalette::Dark, base);
    p.setColor(QPalette::Disabled, QPalette::Text, muted);
    p.setColor(QPalette::Disabled, QPalette::ButtonText, muted);
    p.setColor(QPalette::Disabled, QPalette::WindowText, muted);
    p.setColor(QPalette::Disabled, QPalette::HighlightedText, muted);

    qApp->setPalette(p);

    // Load external modern-dark.qss if present next to opentrack.exe, else embedded Qt resource
    QString qss;
    const QString candidates[] = {
        OPENTRACK_BASE_PATH + QStringLiteral("/modern-dark.qss"),
        OPENTRACK_BASE_PATH + QStringLiteral("/styles/modern-dark.qss"),
        QStringLiteral(":/styles/modern-dark.qss"),
    };
    for (const QString& path : candidates)
    {
        QFile f(path);
        if (f.exists() && f.open(QIODevice::ReadOnly | QIODevice::Text))
        {
            qss = QString::fromUtf8(f.readAll());
            break;
        }
    }

    if (!qss.isEmpty())
        qApp->setStyleSheet(qss);
}

#ifdef _WIN32

static void add_win32_path()
{
    // see https://web.archive.org/web/20180924055536/https://software.intel.com/en-us/articles/limitation-to-the-length-of-the-system-path-variable
    {
        QString lib_path = OPENTRACK_BASE_PATH;
        lib_path.replace("/", "\\");
        QString mod_path = OPENTRACK_BASE_PATH + OPENTRACK_LIBRARY_PATH;
        mod_path.replace("/", "\\");

        const QString orig_path = qgetenv("PATH");

        QString env_path; env_path.reserve(4096);

#if 0
        qDebug() << "orig" << orig_path;
        qDebug() << "libpath" << lib_path;
        qDebug() << "modpath" << mod_path;
#endif

        if (lib_path.isEmpty())
            qDebug() << "env: empty lib_path!";
        else
        {
            if (!QFile(lib_path).exists())
                qDebug() << "env: lib_path doesn't exist, this shouldn't happen!";
            env_path += lib_path;
            env_path += ';';
        }
        if (mod_path.isEmpty())
            qDebug() << "env: can't add mod_path to env PATH";
        else
        {
            if (!QFile(mod_path).exists())
                qDebug() << "env: mod_path doesn't exist, did you install it correctly?";
            env_path += mod_path;
            env_path += ';';
        }

        if (orig_path.isEmpty())
            qDebug() << "env: empty PATH";
        else
            env_path += orig_path;

#if 0
        qDebug() << "data" << env_path.constData();
#endif

        // better length limit than putenv() and SetEnvironmentVariableA
        bool ret = SetEnvironmentVariableW(L"PATH", (const wchar_t*)env_path.constData());

        if (!ret)
            qDebug() << "_putenv() failed with" << (void*)(intptr_t)GetLastError();
    }
}

static void attach_parent_console()
{
    if (GetConsoleWindow() != nullptr)
        return;

    fflush(stdin);
    fflush(stderr);

    if (AttachConsole(ATTACH_PARENT_PROCESS))
    {
        _wfreopen(L"CON", L"w", stdout);
        _wfreopen(L"CON", L"w", stderr);
        _wfreopen(L"CON", L"r", stdin);
        freopen("CON", "w", stdout);
        freopen("CON", "w", stderr);
        freopen("CON", "r", stdin);

        // skip prompt in cmd.exe window
        fprintf(stderr, "\n");
        fflush(stderr);
    }
}

#endif

namespace {

const QString& single_instance_ipc_name()
{
    static const QString name = QStringLiteral("OpenTrackRealSenseD455_SingleInstance_IPC");
    return name;
}

class SingleInstanceGuard final
{
public:
    SingleInstanceGuard() = default;
    ~SingleInstanceGuard() noexcept
    {
        server_.close();
#ifdef _WIN32
        if (mutex_)
        {
            CloseHandle(mutex_);
            mutex_ = nullptr;
        }
#endif
    }

    SingleInstanceGuard(const SingleInstanceGuard&) = delete;
    SingleInstanceGuard& operator=(const SingleInstanceGuard&) = delete;

    bool try_acquire()
    {
#ifdef _WIN32
        mutex_ = CreateMutexW(nullptr, FALSE, L"Local\\OpenTrackRealSenseD455_SingleInstance_Mutex");
        const DWORD err = GetLastError();
        if ((mutex_ && err == ERROR_ALREADY_EXISTS) || (!mutex_ && err == ERROR_ACCESS_DENIED))
        {
            if (mutex_)
            {
                CloseHandle(mutex_);
                mutex_ = nullptr;
            }
            return false;
        }
        return true;
#else
        QLocalSocket probe;
        probe.connectToServer(single_instance_ipc_name(), QIODevice::WriteOnly);
        if (probe.waitForConnected(200))
        {
            probe.disconnectFromServer();
            return false;
        }
        return true;
#endif
    }

    static void notify_existing_instance()
    {
#ifdef _WIN32
        AllowSetForegroundWindow(ASFW_ANY);
#endif
        QLocalSocket sock;
        sock.connectToServer(single_instance_ipc_name(), QIODevice::WriteOnly);
        if (sock.waitForConnected(350))
        {
            sock.write("SHOW\n");
            sock.flush();
            sock.waitForBytesWritten(350);
            sock.disconnectFromServer();
        }
    }

    void start_ipc_listener(QWidget* main_window)
    {
        if (!main_window)
            return;

        QLocalServer::removeServer(single_instance_ipc_name());
        server_.setSocketOptions(QLocalServer::UserAccessOption);
        if (!server_.listen(single_instance_ipc_name()))
        {
            qDebug() << "single-instance: failed to listen on IPC:" << server_.errorString();
            return;
        }

        QObject::connect(&server_, &QLocalServer::newConnection, main_window, [this, main_window] {
            while (QLocalSocket* client = server_.nextPendingConnection())
            {
                client->readAll();
                client->disconnectFromServer();
                client->deleteLater();
            }

            main_window->setWindowState((main_window->windowState() & ~Qt::WindowMinimized) | Qt::WindowActive);
            main_window->showNormal();
            main_window->raise();
            main_window->activateWindow();
#ifdef _WIN32
            if (HWND hwnd = reinterpret_cast<HWND>(main_window->winId()))
            {
                ShowWindow(hwnd, SW_RESTORE);
                SetForegroundWindow(hwnd);
            }
#endif
        });
    }

private:
    QLocalServer server_;
#ifdef _WIN32
    HANDLE mutex_ = nullptr;
#endif
};

} // namespace

static int run_window(std::unique_ptr<QWidget> main_window, SingleInstanceGuard& instance_guard)
{
    if (!main_window->isEnabled())
    {
        qDebug() << "opentrack: exit before window created";
        return 2;
    }

    instance_guard.start_ipc_listener(main_window.get());
    int status = QApplication::exec();

    return status;
}

int otr_main(int argc, char** argv, std::function<std::unique_ptr<QWidget>()> const& make_main_window)
{
#ifdef _WIN32
    (void)setvbuf(stderr, nullptr, _IONBF, 0);
#else
    (void)setvbuf(stderr, nullptr, _IOLBF, 256);
#endif

    set_fp_mask();

#ifdef OTR_X11_THREADS
    enable_x11_threads();
#endif

    QApplication app(argc, argv);

    SingleInstanceGuard instance_guard;
    if (!instance_guard.try_acquire())
    {
        SingleInstanceGuard::notify_existing_instance();
        return 0;
    }

    // Set default before constructing main_window so tray mode can override to false
    QApplication::setQuitOnLastWindowClosed(true);

#ifdef _WIN32
    attach_parent_console();
#endif
    (void)qInstallMessageHandler(qdebug_to_console);
#ifdef _WIN32
    add_win32_path();
#endif

    QDir::setCurrent(OPENTRACK_BASE_PATH);

    set_qt_style();
    apply_modern_dark_theme();
    QTranslator t;

    {
        const char* forced_locale = getenv("OTR_FORCE_LANG");

        if (forced_locale)
        {
            QLocale::setDefault(QLocale(forced_locale)); // force i18n for testing
            qDebug() << "locale:" << forced_locale;
        }

        using namespace options::globals;

        const bool no_i18n = with_global_settings_object([](QSettings& s) {
            return s.value("disable-translation", false).toBool();
        });

        if (forced_locale || !no_i18n)
        {
            (void) t.load(QLocale(), "", "", OPENTRACK_BASE_PATH + "/" OPENTRACK_I18N_PATH, ".qm");
            (void) QCoreApplication::installTranslator(&t);
        }
    }

    int ret = run_window(make_main_window(), instance_guard);

#if 0
    // msvc crashes in Qt plugin system's dtor
    // Note: QLibrary::PreventUnloadHint seems to workaround it
#if defined _MSC_VER
    TerminateProcess(GetCurrentProcess(), 0);
#endif
#endif

    return ret;
}
