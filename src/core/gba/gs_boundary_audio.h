// Golden Sun TLA AGFE: read-only pre-DAC capture and streaming boundary repair.
// No ROM, RAM, CPU register, FIFO, or game reverb state is modified.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <mutex>
#include <vector>
#include "gs_boundary_sinc.h"

namespace gs_boundary {
using U32 = std::uint32_t;
constexpr unsigned N=528, W=15;
constexpr double pi=3.1415926535897932384626433832795;
struct Frame { double l=0, r=0; };
using Block=std::array<Frame,N>;
inline U32 read32(const unsigned char* p) { return U32(p[0]) | U32(p[1])<<8 | U32(p[2])<<16 | U32(p[3])<<24; }
inline int signed16(U32 x) { x&=65535u; return x<32768u?int(x):int(x)-65536; }
inline Block decode(const unsigned char* p) {
    Block b{};
    for(unsigned i=0;i<N;++i){ U32 x=read32(p+4*i); b[i]={double(signed16(x>>16)),double(signed16(x))}; }
    return b;
}
inline void correct(Block& a, Block& b) {
    // Same arithmetic as the audibly validated Track42_Full_B_BoundaryCorrected.wav.
    auto error=[](double p2,double p1,double q0,double q1){return (q0-p1)-.5*((p1-p2)+(q1-q0));};
    const double el=error(a[N-2].l,a[N-1].l,b[0].l,b[1].l);
    const double er=error(a[N-2].r,a[N-1].r,b[0].r,b[1].r);
    for(unsigned j=0;j<W;++j){
        const double w=.25*(1+std::cos(pi*j/W));
        a[N-1-j].l+=el*w; a[N-1-j].r+=er*w;
        b[j].l-=el*w; b[j].r-=er*w;
    }
}
inline int destination(U32 d){ return d==0x02003a90u?0:d==0x02003eb0u?1:d==0x020042d0u?2:-1; }
inline bool signature(const unsigned char* rom){
    if(!rom||std::memcmp(rom+0xac,"AGFE",4)||rom[0xbc]!=0)return false;
    std::uint64_t h=14695981039346656037ull;
    for(unsigned i=0xd6c;i<0x1658;++i)h=(h^rom[i])*1099511628211ull;
    return h==0xf3685a372c07c965ull;
}

inline std::int16_t quantize(double x){return static_cast<std::int16_t>(std::lround(std::max(-32768.0,std::min(32767.0,x))));}
inline std::mutex& mutex(){static std::mutex m;return m;}
// Scope guard: common core audio handoff is eligible only during a GBA audio tick.
inline unsigned& depth(){static thread_local unsigned n=0;return n;}
struct GbaTick { GbaTick(){++depth();} ~GbaTick(){--depth();} };
} // namespace gs_boundary
