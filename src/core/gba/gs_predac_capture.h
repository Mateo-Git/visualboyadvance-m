// Golden Sun TLA pre-quantization capture prototype. No emulated state writes.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace gs_predac {
struct Capture {
    std::FILE* fp = nullptr;
    std::uint32_t count = 0;
    Capture() {
#ifdef _MSC_VER
        char* path = nullptr;
        std::size_t len = 0;
        if (_dupenv_s(&path, &len, "VBAM_GS_PREDAC") == 0 && path && *path) {
            if (fopen_s(&fp, path, "wb") != 0) fp = nullptr;
        }
        std::free(path);
#else
        const char* path = std::getenv("VBAM_GS_PREDAC");
        if (path && *path) fp = std::fopen(path, "wb");
#endif
        if (fp) {
            if (std::fwrite("GSPRE001", 1, 8, fp) != 8) stop();
        }
    }
    void stop() { if (fp) { std::fclose(fp); fp = nullptr; } }
    ~Capture() { stop(); }
    void write(std::uint32_t addr, std::uint32_t dst, std::uint32_t rem,
               std::uint32_t a, std::uint32_t b) {
        if (!fp) return;
        const std::uint32_t words[] = {addr, dst, rem, a, b};
        // Explicit little-endian file format, independent of host alignment.
        unsigned char bytes[20];
        for (unsigned i = 0; i < 5; ++i)
            for (unsigned j = 0; j < 4; ++j)
                bytes[4*i+j] = static_cast<unsigned char>(words[i] >> (8*j));
        if (std::fwrite(bytes, 1, sizeof(bytes), fp) != sizeof(bytes)) { stop(); return; }
        ++count;
        // Bound file size; about 120 emulated seconds at 31536 frames/s.
        if (count >= 1892160u) stop();
    }
};
inline void pair(std::uint32_t addr, std::uint32_t dst, std::uint32_t rem,
                 std::uint32_t a, std::uint32_t b,
                 std::uint32_t r3, std::uint32_t r8, std::uint32_t lr) {
    // ROM signature at 08001368 (can also execute from relocated IWRAM).
    if (addr < 0x03006fc0u || addr > 0x030077f8u || ((addr-0x03006fc0u)&7u) ||
        r3 != 3168u || r8 != 0xff00ff00u || lr != 0x80008000u ||
        rem == 0 || rem > 528u || (rem&1u)) return;
    static Capture capture;
    capture.write(addr, dst, rem, a, b);
}
} // namespace gs_predac
