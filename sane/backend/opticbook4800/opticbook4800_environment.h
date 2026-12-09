// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_ENVIRONMENT_H
#define BACKEND_OPTICBOOK4800_ENVIRONMENT_H

/**
 * @file
 * @brief One-line description of the runtime environment, for remote diagnosis.
 *
 * A log file sent by a user says little unless one knows which binary
 * produced it and on what system. The banner records, once per process and
 * only when the persistent log is available, the backend revision, the GNU
 * build-id of the binary that is really loaded, the compiler, the libusb,
 * kernel and glibc versions and the name of the frontend process. With the
 * build-id and the matching debug symbols, an address or a core dump can be
 * resolved exactly (see docs/DEVELOPMENT.md, "Diagnosing a crash").
 *
 * Everything comes from the process itself (ELF notes, uname, glibc, compile
 * time macros): no command is run, no file is read and no dependency is added.
 * Nothing personal is recorded: no host name, user name or path. Header-only,
 * allocation-free, never throws; it never touches the scanner.
 */

#include "opticbook4800_log.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <sys/utsname.h>

#if defined(__linux__) && defined(__ELF__)
#include <link.h>
#endif

#if defined(__GLIBC__)
#include <errno.h>
#include <gnu/libc-version.h>
#endif

namespace opticbook4800 {
namespace environment {

namespace detail {
#if defined(__linux__) && defined(__ELF__)
struct BuildIdSearch {
    std::uintptr_t address;
    char* out;
    std::size_t capacity;
};

/** Writes @p bytes as lowercase hexadecimal into @p out (NUL terminated, truncated to fit). */
inline void hex(const unsigned char* bytes, std::size_t count, char* out, std::size_t capacity) noexcept
{
    static const char digits[] = "0123456789abcdef";
    std::size_t used = 0;
    for (std::size_t i = 0; i < count && used + 2 < capacity; ++i) {
        out[used++] = digits[bytes[i] >> 4];
        out[used++] = digits[bytes[i] & 0x0f];
    }

    out[used] = '\0';
}

/** dl_iterate_phdr callback: finds the object that contains the address, reads its build-id note. */
inline int find_build_id(struct dl_phdr_info* info, std::size_t, void* data) noexcept
{
    BuildIdSearch* search = static_cast<BuildIdSearch*>(data);
    bool contains = false;
    for (int i = 0; i < info->dlpi_phnum; ++i) {
        const ElfW(Phdr)& header = info->dlpi_phdr[i];
        if (header.p_type != PT_LOAD) continue;
        const std::uintptr_t start = info->dlpi_addr + header.p_vaddr;
        if (search->address >= start && search->address - start < header.p_memsz) contains = true;
    }

    if (!contains) return 0;
    for (int i = 0; i < info->dlpi_phnum; ++i) {
        const ElfW(Phdr)& header = info->dlpi_phdr[i];
        if (header.p_type != PT_NOTE) continue;
        const char* cursor = reinterpret_cast<const char*>(info->dlpi_addr + header.p_vaddr);
        const char* end = cursor + header.p_memsz;
        while (static_cast<std::size_t>(end - cursor) >= sizeof(ElfW(Nhdr))) {
            ElfW(Nhdr) note;
            std::memcpy(&note, cursor, sizeof note);
            const char* name = cursor + sizeof note;
            const std::size_t name_bytes = (note.n_namesz + 3u) & ~3u;
            const std::size_t desc_bytes = (note.n_descsz + 3u) & ~3u;
            if (static_cast<std::size_t>(end - name) < name_bytes + desc_bytes) break;
            const char* desc = name + name_bytes;
            if (note.n_type == NT_GNU_BUILD_ID && note.n_namesz == 4 &&
                std::memcmp(name, "GNU", 4) == 0) {
                hex(reinterpret_cast<const unsigned char*>(desc), note.n_descsz, search->out,
                    search->capacity);
                return 1;
            }

            cursor = desc + desc_bytes;
        }
    }

    return 1;   // the right object, without a build-id
}

/** Anchor: any function of this binary; its address tells which object is ours. */
inline void anchor() noexcept {}
#endif // Linux ELF build-id support

} // namespace detail

/**
 * Writes the GNU build-id of the loaded binary that contains this code as
 * lowercase hex; "none" when the binary carries none (link with
 * `-Wl,--build-id`, which tools/build_sane_backend.sh does), or
 * "unavailable" when Linux ELF inspection is not supported.
 */
inline void build_id(char* out, std::size_t capacity) noexcept
{
#if defined(__linux__) && defined(__ELF__)
    char found[80] = "";
    detail::BuildIdSearch search = {reinterpret_cast<std::uintptr_t>(&detail::anchor), found,
                                    sizeof found};
    dl_iterate_phdr(&detail::find_build_id, &search);
    std::snprintf(out, capacity, "%s", found[0] ? found : "none");
#else
    // Build identity is diagnostic only; do not require ELF on other hosts.
    std::snprintf(out, capacity, "%s", "unavailable");
#endif
}

/** Compiler name and version, from the compile-time macros. */
inline const char* compiler() noexcept
{
#if defined(__clang__)
    return "clang " __clang_version__;
#elif defined(__GNUC__)
    return "gcc " __VERSION__;
#else
    return "unknown compiler";
#endif
}

/**
 * Builds the banner line into @p line (truncated to fit).
 * @param revision The backend revision string.
 * @param libusb Version of libusb ("simulation" for a build without it).
 */
inline void describe(char* line, std::size_t capacity, const char* revision,
                     const char* libusb) noexcept
{
    char id[96];
    build_id(id, sizeof id);

    struct utsname host;
    char kernel[200] = "unknown";
    if (::uname(&host) == 0)
        std::snprintf(kernel, sizeof kernel, "%s %s %s", host.sysname, host.release,
                      host.machine);

#if defined(__GLIBC__)
    const char* glibc = ::gnu_get_libc_version();
    const char* frontend = program_invocation_short_name ? program_invocation_short_name : "unknown";
#else
    const char* glibc = "not glibc";
    const char* frontend = "unknown";
#endif

    std::snprintf(line, capacity,
                  "Environment: backend %s; build-id %s; compiler %s (c++ %ld); libusb %s; "
                  "kernel %s; glibc %s; frontend %s",
                  revision, id, compiler(), static_cast<long>(__cplusplus), libusb, kernel,
                  glibc, frontend);
}

/**
 * Logs the banner at INFO unless it was already logged by this process.
 *
 * Call when the persistent log has just become available: the first call
 * wins, so each process leaves exactly one banner in scanner.log, whichever
 * request happens to come first.
 */
inline void log_once(const char* revision, const char* libusb) noexcept
{
    static std::atomic<bool> logged(false);
    if (logged.exchange(true)) return;
    char line[640];
    describe(line, sizeof line, revision, libusb);
    logging::log_text(logging::Level::Info, "env", line);
}

} // namespace environment
} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_ENVIRONMENT_H
