// Golden Sun TLA AGFE: read-only pre-DAC capture and streaming boundary repair.
// No ROM, RAM, CPU register, FIFO, or game reverb state is modified.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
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
inline bool env_one(const char* name){
#ifdef _MSC_VER
    char* p=nullptr; std::size_t n=0; _dupenv_s(&p,&n,name); bool b=p&&std::strcmp(p,"1")==0; std::free(p);return b;
#else
    const char* p=std::getenv(name);return p&&std::strcmp(p,"1")==0;
#endif
}
inline bool enabled(){static const bool v=env_one("VBAM_GS_BOUNDARY");return v;}
// The audio tick and the ARM interpreter run on the emulation thread. The lock
// also protects state if the frontend's driver changes its execution context.
struct Stream {
    Block pending{}; bool have=false, playing=false;
    int last=-1;
    std::deque<Frame> queue;
    std::int64_t base=0, pos=0;
    std::uint64_t fraction=0;
    // 528 samples per 280896 GBA cycles, 16.777216 MHz clock.
    // Use nominal rate in the offline regression test, exact clock in live mode.
    std::uint64_t numerator=16777216, denominator=532ull*48000;
    std::uint64_t blocks=0,boundaries=0,rendered=0,underruns=0,overruns=0,resets=0,clipped=0,native_calls=0,enhanced_calls=0;
    unsigned max_queue=0; std::uint64_t last_report=0;
    std::FILE* log=nullptr;
    explicit Stream(bool nominal=false,bool logging=false){
        if(nominal){numerator=31536;denominator=48000;}
        if(logging){
#ifdef _MSC_VER
            char* path=nullptr;std::size_t n=0; _dupenv_s(&path,&n,"VBAM_GS_BOUNDARY_LOG");
            if(path&&*path)fopen_s(&log,path,"wb");std::free(path);
#else
            const char* path=std::getenv("VBAM_GS_BOUNDARY_LOG");if(path&&*path)log=std::fopen(path,"wb");
#endif
            if(log)std::fputs("blocks,boundaries,rendered_frames,enhanced_calls,native_calls,underruns,overruns,resets,clipped,max_queue,queued\n",log);
        }
    }
    ~Stream(){report();if(log)std::fclose(log);}
    void report(){if(log){std::fprintf(log,"%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%u,%zu\n",(unsigned long long)blocks,(unsigned long long)boundaries,(unsigned long long)rendered,(unsigned long long)enhanced_calls,(unsigned long long)native_calls,(unsigned long long)underruns,(unsigned long long)overruns,(unsigned long long)resets,(unsigned long long)clipped,max_queue,queue.size());std::fflush(log);}}
    void clear(){have=false;playing=false;last=-1;queue.clear();base=pos=0;fraction=0;++resets;}
    void push(Block b,int dst){
        if(dst<0)return;
        if(have&&dst!=(last+1)%3)clear();
        // Limit the backlog; a stopped frontend must never accumulate unbounded audio.
        if(queue.size()>8*N){++overruns;clear();}
        ++blocks;
        if(have){correct(pending,b);++boundaries;queue.insert(queue.end(),pending.begin(),pending.end());}
        pending=b;have=true;last=dst;max_queue=std::max(max_queue,unsigned(queue.size()));
        if(blocks-last_report>=60){last_report=blocks;report();}
    }
    Frame at(std::int64_t index) const { if(index<base||index-base>=std::int64_t(queue.size()))return {};return queue[std::size_t(index-base)]; }
    // Append the last uncorrected tail only for offline regression, not live playback.
    void finish_offline(){if(have){queue.insert(queue.end(),pending.begin(),pending.end());have=false;} for(int i=0;i<12;++i)queue.push_back({});}
    bool ready(unsigned count,bool startup=true) const {
        if(!count)return false;
        if(startup&&!playing&&queue.size()<2*N)return false;
        auto lastpos=pos+std::int64_t((fraction+std::uint64_t(count-1)*numerator)/denominator);
        return lastpos+10<base+std::int64_t(queue.size());
    }
    // A streaming equivalent of scipy.signal.resample_poly's Kaiser(5), 1000:657
    // kernel used by the validated WAVs. Phase is rounded down for exact nominal tests.
    Frame next(){
        const unsigned phase=unsigned(fraction*1000/denominator);
        Frame v{};
        for(int j=-10;j<=10;++j){const auto x=at(pos+j);const double c=sinc_coeff[phase][j+10];v.l+=c*x.l;v.r+=c*x.r;}
        fraction+=numerator;pos+=std::int64_t(fraction/denominator);fraction%=denominator;
        while(base<pos-10&&!queue.empty()){queue.pop_front();++base;}
        return v;
    }
    static std::int16_t quantize(double x){return static_cast<std::int16_t>(std::lround(std::max(-32768.0,std::min(32767.0,x))));}
    bool render(std::uint16_t* out,unsigned frames,double gain){
        if(!ready(frames)){
            ++native_calls;
            if(playing){++underruns;report();clear();}
            return false;
        }
        playing=true;++enhanced_calls;
        for(unsigned i=0;i<frames;++i){auto v=next();v.l*=gain;v.r*=gain;
            if(v.l>32767||v.l<-32768||v.r>32767||v.r<-32768)++clipped;
            out[2*i]=static_cast<std::uint16_t>(quantize(v.l));out[2*i+1]=static_cast<std::uint16_t>(quantize(v.r));
        }
        rendered+=frames;return true;
    }
};
inline std::mutex& mutex(){static std::mutex m;return m;}
inline Stream& stream(){static Stream s(false,true);return s;}
inline void reset(){if(enabled()){std::lock_guard<std::mutex> lock(mutex());stream().clear();}}
inline void capture(U32 addr,U32 dst,U32 rem,U32 a,U32 b,U32 r3,U32 r8,U32 lr,const unsigned char* iw,const unsigned char* rom){
    if(!enabled()||!iw||addr!=0x03006fc0u||rem!=176u||r3!=3168u||r8!=0xff00ff00u||lr!=0x80008000u||destination(dst)<0)return;
    const auto p=iw+0x6fc0;
    if(read32(p)!=a||read32(p+4)!=b||!signature(rom))return;
    std::lock_guard<std::mutex> lock(mutex());stream().push(decode(p),destination(dst));
}
// Scope guard: common core audio handoff is eligible only during a GBA audio tick.
inline unsigned& depth(){static thread_local unsigned n=0;return n;}
struct GbaTick { GbaTick(){++depth();} ~GbaTick(){--depth();} };
struct Handoff {
    std::vector<std::uint16_t> buffer;
    const void* original=nullptr;int bytes=0;bool used=false;
};
inline Handoff& handoff(){static thread_local Handoff h;return h;}
// Length at this VBA-M handoff is bytes, independently confirmed by the earlier
// XAudio2 diagnostic. Preserve buffer length and driver API. No audio device access.
template<class T> inline T* output(T* in,int bytes,long rate,double gain=1.0){
    auto& h=handoff();h.used=false;h.original=in;h.bytes=bytes;
    if(!enabled()||!depth()||!in||bytes<=0||bytes%4||bytes>16384||rate!=48000||!std::isfinite(gain)||gain<0||gain>4)return in;
    std::lock_guard<std::mutex> lock(mutex());
    h.buffer.resize(std::size_t(bytes)/2);
    // Preserve a native silent block (mute/paused paths), rather than playing music
    // in a state the native core has silenced. Reset prevents stale playback.
    bool nonzero=false;for(int i=0;i<bytes/2;++i){if(in[i]!=0){nonzero=true;break;}}
    if(!nonzero){++stream().native_calls;if(stream().playing)stream().clear();return in;}
    if(!stream().render(h.buffer.data(),unsigned(bytes/4),gain))return in;
    h.used=true;return reinterpret_cast<T*>(h.buffer.data());
}
template<class T> inline T* recorded(T* in,int bytes){
    auto& h=handoff();if(enabled()&&depth()&&h.used&&h.original==in&&h.bytes==bytes){h.used=false;return reinterpret_cast<T*>(h.buffer.data());}return in;
}
template<class T> inline T* output_gba(T* in,int bytes,long rate,double gain=1.0){GbaTick gate;return output(in,bytes,rate,gain);}
template<class T> inline T* recorded_gba(T* in,int bytes){GbaTick gate;return recorded(in,bytes);}
} // namespace gs_boundary
