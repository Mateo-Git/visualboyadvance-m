// Golden Sun TLA: whole-block, read-only mixer snapshot.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace gs_predac {
inline std::uint32_t read32(const unsigned char* p) {
    return std::uint32_t(p[0]) | (std::uint32_t(p[1]) << 8) |
           (std::uint32_t(p[2]) << 16) | (std::uint32_t(p[3]) << 24);
}
struct Capture {
    std::FILE* fp = nullptr;
    unsigned count = 0;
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
        if (fp && std::fwrite("GSPRE002", 1, 8, fp) != 8) stop();
    }
    void stop() { if (fp) { std::fclose(fp); fp = nullptr; } }
    ~Capture() { stop(); }
    void write(std::uint32_t dst, const unsigned char* p) {
        if (!fp) return;
        unsigned char meta[4];
        for (unsigned j=0; j<4; ++j)
            meta[j]=static_cast<unsigned char>(dst >> (8*j));
        if (std::fwrite(meta,1,4,fp)!=4 ||
            std::fwrite(p,1,528*4,fp)!=528*4) { stop(); return; }
        // About 180 emulated seconds, ~23 MB maximum.
        if (++count >= 10750u) stop();
    }
};
inline void snapshot(std::uint32_t addr, std::uint32_t dst, std::uint32_t rem,
                     std::uint32_t a, std::uint32_t b, std::uint32_t r3,
                     std::uint32_t r8, std::uint32_t lr,
                     const unsigned char* iwram) {
    if (addr != 0x03006fc0u || rem != 176u ||
        (dst != 0x02003a90u && dst != 0x02003eb0u && dst != 0x020042d0u) ||
        r3 != 3168u || r8 != 0xff00ff00u || lr != 0x80008000u || !iwram) return;
    const unsigned char* p = iwram + 0x6fc0;
    // Confirm that this is the same buffer as the actual ARM register load.
    if (read32(p)!=a || read32(p+4)!=b) return;
    static Capture capture;
    capture.write(dst,p);
}
} // namespace gs_predac
