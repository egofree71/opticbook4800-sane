// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Direct ELF loader regression test for the simulation backend only. */
#include <sane/sane.h>
#include <dlfcn.h>
#include <dirent.h>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <thread>

namespace {
void check(bool ok, const char* why)
{
    if (!ok) throw std::runtime_error(why);
}

template <typename Function>
Function symbol(void* library, const char* name)
{
    void* value = ::dlsym(library, name);
    check(value != nullptr, name);
    // POSIX specifies conversion of the dlsym result to a function pointer.
    return reinterpret_cast<Function>(value);
}

struct Backend {
    explicit Backend(const char* path) : library(::dlopen(path, RTLD_NOW | RTLD_LOCAL))
    {
        check(library != nullptr, "dlopen failed");
        init = symbol<decltype(init)>(library, "sane_opticbook4800_init");
        exit = symbol<decltype(exit)>(library, "sane_opticbook4800_exit");
        devices = symbol<decltype(devices)>(library, "sane_opticbook4800_get_devices");
        open = symbol<decltype(open)>(library, "sane_opticbook4800_open");
        close = symbol<decltype(close)>(library, "sane_opticbook4800_close");
        start = symbol<decltype(start)>(library, "sane_opticbook4800_start");
        read = symbol<decltype(read)>(library, "sane_opticbook4800_read");
    }
    void* library;
    SANE_Status (*init)(SANE_Int*, SANE_Auth_Callback);
    void (*exit)();
    SANE_Status (*devices)(const SANE_Device***, SANE_Bool);
    SANE_Status (*open)(SANE_String_Const, SANE_Handle*);
    void (*close)(SANE_Handle);
    SANE_Status (*start)(SANE_Handle);
    SANE_Status (*read)(SANE_Handle, SANE_Byte*, SANE_Int, SANE_Int*);

    SANE_Handle open_fixture()
    {
        SANE_Int version = 0;
        check(init(&version, nullptr) == SANE_STATUS_GOOD, "init failed");
        const SANE_Device** list = nullptr;
        check(devices(&list, SANE_TRUE) == SANE_STATUS_GOOD && list && list[0] &&
              std::strstr(list[0]->model, "SIMULATION, no hardware"), "not a simulation library");
        SANE_Handle handle = nullptr;
        check(open("opticbook4800", &handle) == SANE_STATUS_GOOD && handle, "open failed");
        return handle;
    }
    void unload()
    {
        check(::dlclose(library) == 0, "dlclose failed");
    }
};

std::string contents(const std::string& path)
{
    std::ifstream file(path);
    return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

void wait_event(const std::string& path, std::size_t offset, const char* event)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
        const auto text = contents(path);
        if (text.find(event, offset) != std::string::npos) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    throw std::runtime_error(std::string("missing event: ") + event);
}

unsigned fd_count()
{
    DIR* directory = ::opendir("/proc/self/fd");
    check(directory != nullptr, "cannot inspect descriptors");
    unsigned count = 0;
    while (::readdir(directory)) ++count;
    ::closedir(directory);
    return count;
}

void verify_lock_free(const std::string& state)
{
    const int fd = ::open((state + "/scanner.lock").c_str(), O_RDWR);
    check(fd >= 0, "lock file missing");
    const bool free = ::flock(fd, LOCK_EX | LOCK_NB) == 0;
    ::close(fd);
    check(free, "scanner lock still held");
}

void start_active(Backend& backend, SANE_Handle handle, const std::string& log,
                  std::size_t before)
{
    check(::setenv("OPTICBOOK4800_SIM_FIRST_MAIN_BULK_MS", "500", 1) == 0, "setenv");
    check(backend.start(handle) == SANE_STATUS_GOOD, "start failed");
    wait_event(log, before, "MAIN_SCAN_SENT\n");
}
}

int main(int argc, char** argv)
{
    try {
        check(argc == 4, "usage: lifecycle DSO fixture scenario");
        const std::string state = argv[2], log = state + "/scanner.log", scenario = argv[3];
        check(::setenv("OPTICBOOK4800_SIM_STATE_DIR", state.c_str(), 1) == 0, "setenv");
        const unsigned initial_fds = fd_count();
        if (scenario == "process-exit" || scenario == "implicit-unload") {
            Backend backend(argv[1]);
            auto handle = backend.open_fixture();
            start_active(backend, handle, log, 0);
            // The process exit fallback must join an active worker. Implicit
            // dlclose is exercised only on an explicitly unpinned test DSO.
            if (scenario == "implicit-unload") {
                backend.unload();
                wait_event(log, 0, "CANCEL_RESTED\n");
                verify_lock_free(state);
                check(fd_count() == initial_fds, "implicit unload leaked descriptors");
            }
            return 0;
        }
        if (scenario == "incident-reload") {
            // A failed main transfer must not become a fresh session just
            // because the same frontend calls sane_exit and reopens SANE.
            {
                Backend backend(argv[1]);
                auto handle = backend.open_fixture();
                check(::setenv("OPTICBOOK4800_SIM_FAULT", "main-disconnect:1", 1) == 0,
                      "set fault");
                check(backend.start(handle) == SANE_STATUS_GOOD, "fault start");
                SANE_Byte buffer[1024];
                SANE_Int got = 0;
                check(backend.read(handle, buffer, sizeof buffer, &got) == SANE_STATUS_IO_ERROR &&
                      got == 0, "fault exposed image");
                backend.exit();
                wait_event(log, 0, "UNCERTAIN\n");
                verify_lock_free(state);
                backend.unload();
            }
            check(::unsetenv("OPTICBOOK4800_SIM_FAULT") == 0, "clear fault");
            const auto before = contents(log).size();
            {
                Backend backend(argv[1]);
                auto handle = backend.open_fixture();
                check(backend.start(handle) == SANE_STATUS_GOOD, "refusal start");
                SANE_Byte buffer[1024];
                SANE_Int got = 0;
                check(backend.read(handle, buffer, sizeof buffer, &got) == SANE_STATUS_IO_ERROR &&
                      got == 0, "reload reconciled uncertain state");
                backend.exit();
                const auto suffix = contents(log).substr(before);
                check(suffix.find("MAIN_SCAN_SENT\n") == std::string::npos &&
                      suffix.find("LOCK_BEGIN\n") == std::string::npos &&
                      suffix.find("BEGIN_RECOVERY\n") == std::string::npos,
                      "reload started motion after uncertainty");
                verify_lock_free(state);
                check(fd_count() == initial_fds, "incident cleanup leaked descriptors");
                backend.unload();
            }
            std::cout << "DSO_INCIDENT_RELOAD_OK\n";
            return 0;
        }
        if (scenario == "cycles") {
            for (unsigned i = 0; i < 3; ++i) {
                Backend backend(argv[1]);
                auto handle = backend.open_fixture();
                const auto before = contents(log).size();
                start_active(backend, handle, log, before);
                if (i == 0) {
                    backend.close(handle);
                    verify_lock_free(state);
                }
                // On the other iterations exit itself must stop and join the active worker.
                backend.exit();
                backend.exit(); // idempotent cleanup even if called a second time
                wait_event(log, before, "CANCEL_RESTED\n");
                verify_lock_free(state);
                check(fd_count() == initial_fds, "exit leaked descriptors");
                backend.unload();
                // The Linux standalone DSO must retain process-local incident provenance.
                void* resident = ::dlopen(argv[1], RTLD_NOLOAD | RTLD_NOW);
                check(resident != nullptr, "backend lost process-lifetime residency");
                ::dlclose(resident);
            }
            std::cout << "DSO_LIFECYCLE_OK\n";
            return 0;
        }
        if (scenario == "unpinned-cycles") {
            for (unsigned i = 0; i < 3; ++i) {
                Backend backend(argv[1]);
                auto handle = backend.open_fixture();
                const auto before = contents(log).size();
                start_active(backend, handle, log, before);
                backend.exit();
                wait_event(log, before, "CANCEL_RESTED\n");
                verify_lock_free(state);
                check(fd_count() == initial_fds, "exit leaked descriptors");
                backend.unload();
                void* resident = ::dlopen(argv[1], RTLD_NOLOAD | RTLD_NOW);
                if (resident) ::dlclose(resident);
                check(resident == nullptr, "test DSO failed to unload");
            }
            std::cout << "DSO_UNPINNED_OK\n";
            return 0;
        }
        throw std::runtime_error("unknown scenario");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
